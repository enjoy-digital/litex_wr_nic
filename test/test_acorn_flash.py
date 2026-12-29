#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""SPI flash updates of the Acorn over PCIe: the --with-spi-flash gateware and tools/acorn_flash.py
against a simulated flash."""

import io
import json
import os
import struct
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import acorn_flash
import spi_flash
import tang_flash

IDCODE = 0x13636093 # XC7A200T, silicon revision 1.

# Bitstreams ---------------------------------------------------------------------------------------

def crc_reference(reg, value, crc):
    """Bit by bit, as the configuration logic computes it (CRC-32C, 5-bit address after the data)."""
    v = (reg << 32) | value
    for bit in range(37):
        crc = (crc >> 1) ^ (0x82f63b78 if ((v >> bit) ^ crc) & 1 else 0)
    return crc

def bitstream(wbstar=0, iprog=False, timer=0x4007ef40, idcode=0x03636093, size=70000,
    usr_access=acorn_flash.FLASH_ACCESS_ID):
    """Registers in the order Vivado writes them, a payload (FDRI, type 2 packet), CRC and DESYNC."""
    words = [0xaa995566, 0x20000000]
    crc   = 0
    def write(reg, value):
        nonlocal crc
        words.extend([0x30000001 | (reg << 13), value])
        crc = 0 if (reg, value) == (0x04, 0x07) else crc_reference(reg, value, crc)
    for reg, value in ((0x1f, 0x26b), (0x04, 0x12), (0x11, timer), (0x10, wbstar),
        (0x04, 0xf if iprog else 0), (0x04, 0x7), (0x09, 0x02223fe5)):
        write(reg, value)
    if usr_access is not None:
        write(0x0d, usr_access)
    write(0x0c, idcode)
    payload = [(0x01020304*n) & 0xffffffff for n in range(size//4 - 60)]
    words.extend([0x30004000, 0x50000000 | len(payload)] + payload)
    for value in payload:
        crc = crc_reference(0x02, value, crc)
    words.extend([0x30000001, crc, 0x30008001, 0x0d])
    header = b"\xff"*32 + bytes.fromhex("000000bb11220044") + b"\xff"*8
    data   = header + struct.pack(f">{len(words)}I", *words)
    return data + bytes.fromhex("20000000")*((size - len(data))//4)

OPERATIONAL = bitstream()
FALLBACK    = bitstream(wbstar=0x400000, iprog=True)
PLAIN       = bitstream(timer=0, usr_access=None)

def test_parse_bitstream():
    info = acorn_flash.parse_bitstream(FALLBACK)
    end  = info.pop("end")
    assert info == dict(iprog=True, wbstar=0x400000, timer=0x4007ef40, idcode=0x03636093,
        usr_access=0x4c58464c)
    assert FALLBACK[end - 8:end] == bytes.fromhex("300080010000000d")
    assert not acorn_flash.parse_bitstream(OPERATIONAL)["iprog"]
    for data in (b"\xff"*4096, b"\x00\x09" + OPERATIONAL, b""): # Blank, .bit header, empty.
        with pytest.raises(acorn_flash.BitstreamError):
            acorn_flash.parse_bitstream(data)

def test_parse_bitstream_detects_damage():
    for size in (1024, 40000, acorn_flash.parse_bitstream(OPERATIONAL)["end"] - 4):
        assert acorn_flash.parse_bitstream(OPERATIONAL[:size])["end"] is None
    damaged = bytearray(OPERATIONAL)
    damaged[33333] ^= 0x10
    with pytest.raises(acorn_flash.BitstreamError, match="CRC"):
        acorn_flash.parse_bitstream(bytes(damaged))

@pytest.mark.parametrize("data, fallback, match", [
    (PLAIN,                             False, "not an operational"),
    (FALLBACK,                          False, "not an operational"),
    (OPERATIONAL,                       True,  "not a fallback"),
    (bitstream(idcode=0x03631093),      False, "IDCODE"),
    (OPERATIONAL + bytes(0x400000),     False, "bytes, more"),
    (OPERATIONAL[:50000],               False, "incomplete"),
    (FALLBACK[:300],                    True,  "incomplete"),
    (bitstream(timer=0x40000100),       False, "watchdog"),
    (bitstream(usr_access=None),        False, "no flash access"),
    (bitstream(usr_access=None, wbstar=0x400000, iprog=True), True, "no flash access"),
])
def test_check_image_refuses(data, fallback, match):
    with pytest.raises(acorn_flash.BitstreamError, match=match):
        acorn_flash.check_image(data, IDCODE, fallback)

def test_check_image_accepts():
    acorn_flash.check_image(OPERATIONAL, IDCODE, fallback=False)
    acorn_flash.check_image(FALLBACK,    IDCODE, fallback=True)
    acorn_flash.check_image(bitstream(usr_access=None), IDCODE, fallback=False, force=True)

def test_boot_status():
    assert acorn_flash.boot_status(0x0000_0105) == ["valid, iprog", "valid"]
    assert acorn_flash.boot_status(0) == ["-", "-"]

def test_icap_read_waits_for_the_previous_read_to_clear():
    # done stays set for some polls after read is cleared (slow ICAP clock).
    state = dict(read=1, done=1, lag=3, addr=None)
    def write_read(value):
        state["read"], state["lag"] = value, 3
    def read_done():
        if state["lag"]:
            state["lag"] -= 1
        else:
            state["done"] = state["read"]
        return state["done"]
    values = {acorn_flash.REG_IDCODE: IDCODE, acorn_flash.REG_BOOTSTS: 0x5}
    def write_addr(value):
        assert state["done"] == 0
        state["addr"] = value
    bus = SimpleNamespace(regs=SimpleNamespace(
        icap_addr = Reg(write=write_addr),
        icap_read = Reg(write=write_read),
        icap_done = Reg(read=read_done),
        icap_data = Reg(read=lambda: values[state["addr"]]),
    ))
    assert acorn_flash.icap_read(bus, acorn_flash.REG_IDCODE) == IDCODE
    assert acorn_flash.icap_read(bus, acorn_flash.REG_BOOTSTS) == 0x5
    state["read"] = state["done"] = 1
    bus.regs.icap_done = Reg(read=lambda: 1)
    with pytest.raises(TimeoutError):
        acorn_flash.icap_read(bus, acorn_flash.REG_IDCODE, timeout=0.02)

# Simulated Flash ----------------------------------------------------------------------------------

class Reg:
    def __init__(self, read=None, write=None):
        self.read, self.write = read, write

class FlashModel:
    """S25FL256S behind the CSRs of a master-only LiteSPI: NOR semantics (program clears bits,
    WREN needed), transfers of up to 32 bits with CS held, errors latched until CLSR."""
    def __init__(self, size=0x800000, jedec=0x010219, status=0, config=0x02):
        self.mem     = bytearray(b"\xff"*size)
        self.jedec   = jedec
        self.sr      = status
        self.cr      = config
        self.wel     = False
        self.rx      = []
        self.stream  = b""
        self.len     = 0
        self.selected = False
        self.erases  = []
        self.corrupt = None # Address of a byte that does not program.
        self.fail    = None # Address of a block whose erase fails.
        self.stop    = None # Programmed page that raises, as an interruption would.
        self.down    = False
        self.regs = SimpleNamespace(
            spiflash_phy_clk_divisor  = Reg(write=lambda v: None),
            spiflash_master_cs        = Reg(write=self.cs),
            spiflash_master_phyconfig = Reg(write=lambda v: setattr(self, "len", v & 0xff)),
            spiflash_master_rxtx      = Reg(read=lambda: self.rx.pop(0), write=self.xfer),
            spiflash_master_status    = Reg(read=lambda: 0xffffffff if self.down else
                0b01 | (0b10 if self.rx else 0)),
        )

    def cs(self, value):
        if bool(value) == self.selected:
            return
        self.selected = bool(value)
        if value:
            self.stream = b""
            return
        cmd, addr = self.stream[:1], int.from_bytes(self.stream[1:4], "big")
        if cmd == b"\x30":
            self.sr &= ~0x60
        elif cmd == b"\x04":
            self.sr &= ~0x01
            self.wel = False
        elif self.sr & 0x60:
            return
        elif cmd == b"\x06":
            self.wel = True
        elif cmd == b"\xd8":
            assert self.wel and len(self.stream) == 4
            addr &= ~0xffff
            self.wel = False
            if addr == self.fail:
                self.sr |= 0x21 # E_ERR, WIP.
                return
            self.mem[addr:addr + 0x10000] = b"\xff"*0x10000
            self.erases.append(addr)
        elif cmd == b"\x02":
            data = self.stream[4:]
            assert self.wel and (addr % 256) + len(data) <= 256
            if addr == self.stop:
                raise KeyboardInterrupt
            for i, byte in enumerate(data):
                if addr + i != self.corrupt:
                    self.mem[addr + i] &= byte
            self.wel = False

    def xfer(self, value):
        n     = self.len//8
        start = len(self.stream)
        self.stream += (value & ((1 << self.len) - 1)).to_bytes(n, "big")
        cmd, addr = self.stream[0], int.from_bytes(self.stream[1:4], "big")
        out = bytearray(n)
        for i in range(n):
            pos = start + i
            if cmd == 0x05 and pos >= 1:
                out[i] = self.sr | (self.wel << 1)
            elif self.sr & 0x60: # Ignored until CLSR.
                out[i] = 0xff
            elif cmd == 0x9f and 1 <= pos <= 3:
                out[i] = self.jedec.to_bytes(3, "big")[pos - 1]
            elif cmd == 0x35 and pos >= 1:
                out[i] = self.cr
            elif cmd == 0x03 and pos >= 4:
                out[i] = self.mem[addr + pos - 4]
        self.rx.append(int.from_bytes(out, "big"))

def flash_with(at_0=b"", at_4m=b"", **kwargs):
    model = FlashModel(**kwargs)
    model.mem[:len(at_0)] = at_0
    model.mem[0x400000:0x400000 + len(at_4m)] = at_4m
    return model, acorn_flash.AcornFlash(model)

def update(flash, **kwargs):
    acorn_flash.update(flash, IDCODE, acorn_flash.read_image(flash, 0), **kwargs)

def at(model, offset, size):
    return bytes(model.mem[offset:offset + size])

def test_check_reads_the_id_and_the_protection():
    assert flash_with()[1].check() == 0x010219
    for jedec in (0, 0xffffff, 0x01020c):
        with pytest.raises(RuntimeError, match="JEDEC"):
            flash_with(jedec=jedec)[1].check()
    with pytest.raises(RuntimeError, match="protected"):
        flash_with(status=0b00100)[1].check()
    with pytest.raises(RuntimeError, match="QUAD"):
        flash_with(config=0)[1].check()

def test_check_recovers_from_an_interrupted_run():
    model, _ = flash_with(status=0x21) # Erase error of the previous run.
    assert acorn_flash.AcornFlash(model).check() == 0x010219
    model.cs(1)                        # Left selected in the middle of a read.
    model.stream = b"\x03\x00\x00\x00"
    assert acorn_flash.AcornFlash(model).check() == 0x010219

def test_link_loss_is_an_error_not_a_hang():
    model, flash = flash_with()
    model.down = True
    with pytest.raises(ConnectionError, match="link down"):
        flash.read(0, 1024)

def test_read_image():
    model, flash = flash_with(at_0=FALLBACK, at_4m=OPERATIONAL)
    fallback, operational = [acorn_flash.read_image(flash, offset) for offset in (0, 0x400000)]
    assert acorn_flash.is_complete(fallback) and acorn_flash.is_fallback(fallback)
    assert acorn_flash.is_complete(operational)
    assert "0x400000" in acorn_flash.describe(fallback) and "with flash" in acorn_flash.describe(fallback)
    model.mem[40000:0x10000] = b"\xff"*(0x10000 - 40000) # Interrupted write.
    assert not acorn_flash.is_complete(acorn_flash.read_image(flash, 0))
    assert acorn_flash.read_image(flash_with()[1], 0) == "blank"
    assert "plain image" in acorn_flash.describe(acorn_flash.read_image(flash_with(at_0=PLAIN)[1], 0))

def test_update_only_writes_the_operational_region():
    model, flash = flash_with(at_0=FALLBACK, at_4m=b"\x00"*0x20000)
    update(flash, operational=OPERATIONAL)
    assert at(model, 0x400000, len(OPERATIONAL)) == OPERATIONAL
    assert at(model, 0, len(FALLBACK)) == FALLBACK
    assert model.erases == [0x400000, 0x410000]

@pytest.mark.parametrize("at_0, match", [
    (b"",                                                    "no fallback image at 0"),
    (PLAIN,                                                  "no fallback image at 0"),
    (FALLBACK[:50000],                                       "no fallback image at 0"),
    (bitstream(usr_access=None, wbstar=0x400000, iprog=True), "no flash access"),
])
def test_update_needs_a_working_fallback_image(at_0, match):
    model, flash = flash_with(at_0=at_0)
    with pytest.raises(acorn_flash.BitstreamError, match=match):
        update(flash, operational=OPERATIONAL)
    assert model.erases == []

def test_install_writes_the_fallback_image_last():
    model, flash = flash_with(at_0=PLAIN)
    update(flash, operational=OPERATIONAL, fallback=FALLBACK)
    assert model.erases == [0x400000, 0x410000, 0x000000, 0x010000]
    assert at(model, 0, len(FALLBACK)) == FALLBACK
    assert at(model, 0x400000, len(OPERATIONAL)) == OPERATIONAL

def test_a_bad_operational_write_leaves_the_boot_image():
    for attr in ("corrupt", "fail"):
        model, flash = flash_with(at_0=PLAIN)
        flash.check()
        setattr(model, attr, 0x400000 + 5001 if attr == "corrupt" else 0x410000)
        with pytest.raises(RuntimeError, match="read-back differs|erase/program error"):
            update(flash, operational=OPERATIONAL, fallback=FALLBACK)
        assert at(model, 0, len(PLAIN)) == PLAIN
        assert isinstance(acorn_flash.read_image(flash, 0x400000), str) # No header: written last.
        assert flash.check() == 0x010219

def test_an_interrupted_fallback_write_warns_and_never_looks_complete():
    model, flash = flash_with(at_0=PLAIN)
    model.stop = 0x8000
    with pytest.raises(RuntimeError, match="do not power cycle"):
        update(flash, operational=OPERATIONAL, fallback=FALLBACK)
    assert isinstance(acorn_flash.read_image(flash, 0), str) # No header: written last.
    model.stop = None
    update(flash, operational=OPERATIONAL, fallback=FALLBACK) # The same command again.
    assert acorn_flash.is_complete(acorn_flash.read_image(flash, 0))

def test_a_lost_terminal_does_not_stop_the_fallback_write(monkeypatch):
    model, flash = flash_with(at_0=PLAIN)
    class Terminal(io.StringIO):
        def write(self, text):
            if 0 in model.erases: # The boot image is being replaced.
                raise OSError(5, "Input/output error")
            return len(text)
    terminal = Terminal()
    monkeypatch.setattr(sys, "stdout", terminal)
    update(flash, operational=OPERATIONAL, fallback=FALLBACK)
    assert sys.stdout is terminal
    assert at(model, 0, len(FALLBACK)) == FALLBACK

def test_bad_files_are_refused_before_any_write():
    model, flash = flash_with()
    with pytest.raises(acorn_flash.BitstreamError):
        update(flash, operational=OPERATIONAL, fallback=OPERATIONAL)
    assert model.erases == []

def test_reload_needs_images_to_start():
    fallback, operational, plain = map(acorn_flash.parse_bitstream, (FALLBACK, OPERATIONAL, PLAIN))
    acorn_flash.check_reload(fallback, operational)
    acorn_flash.check_reload(plain, "blank")
    for at_0, at_4m in (("blank", operational), (fallback, "blank"),
        (fallback, acorn_flash.parse_bitstream(OPERATIONAL[:50000]))):
        with pytest.raises(acorn_flash.BitstreamError, match="no reload"):
            acorn_flash.check_reload(at_0, at_4m)

@pytest.mark.parametrize("bootsts, ok", [(0x05, True), (0x03, False), (0x0b, False), (0x21, False)])
def test_check_boot_reports_a_fallback(monkeypatch, bootsts, ok):
    monkeypatch.setattr(acorn_flash, "PCIeBAR", lambda *args: SimpleNamespace(close=lambda: None))
    monkeypatch.setattr(acorn_flash, "icap_read", lambda bus, reg: bootsts)
    assert acorn_flash.check_boot(SimpleNamespace(pcie="x", csr_csv="y")) is ok

@pytest.mark.parametrize("vendor, device, ok", [
    ("0x10ee", "0xe021", True), ("0x22c2", "0xe021", False), ("0x10ee", "0x7021", False), ("0x144d", "0xa808", False)])
def test_other_devices_are_refused(monkeypatch, vendor, device, ok):
    ids = {"vendor": vendor, "device": device}
    monkeypatch.setattr(acorn_flash, "open", lambda path: io.StringIO(ids[path.split("/")[-1]] + "\n"), raising=False)
    if ok:
        acorn_flash.check_board("0000:05:00.0")
    else:
        with pytest.raises(RuntimeError, match="not an Acorn NIC"):
            acorn_flash.check_board("0000:05:00.0")

def test_other_images_are_refused():
    def bus(ident):
        words = [0]*0x200 + list(ident.encode()) + [0]*(acorn_flash.IDENTIFIER_SIZE - len(ident))
        return SimpleNamespace(bdf="0000:05:00.0", words=words)
    acorn_flash.check_identifier(bus("LitePCIe/LiteEth NIC with LiteX Acorn Baseboard Mini (SFP0) 2026-12-28"))
    with pytest.raises(RuntimeError, match="does not run an Acorn image"):
        acorn_flash.check_identifier(bus("LiteX-WR-NIC on SPEC-A7"))

def test_bar_access_enables_a_device_without_driver(monkeypatch, tmp_path):
    (tmp_path / "enable").write_text("0\n")
    (tmp_path / "resource0").write_bytes(bytes(4096))
    (tmp_path / "csr.csv").write_text("csr_register,ctrl_scratch,0x4,1,rw\n")
    path = lambda name: str(name).replace("/sys/bus/pci/devices/x", str(tmp_path))
    monkeypatch.setattr(spi_flash, "open", lambda name, mode="r": open(path(name), mode), raising=False)
    monkeypatch.setattr(spi_flash.os.path, "getsize", lambda name, getsize=os.path.getsize: getsize(path(name)))
    bus = spi_flash.PCIeBAR("x", str(tmp_path / "csr.csv"))
    bus.close()
    assert (tmp_path / "enable").read_text() == "1"

def test_multiboot_images_have_to_fit(tmp_path):
    import acorn_liteeth_nic
    small, large = tmp_path / "small.bin", tmp_path / "large.bin"
    small.write_bytes(bytes(0x400000))
    large.write_bytes(bytes(0x400001))
    acorn_liteeth_nic.check_multiboot_sizes(small, small)
    with pytest.raises(SystemExit, match="large.bin is larger"):
        acorn_liteeth_nic.check_multiboot_sizes(small, large)

def test_write_flash_for_the_tang():
    model, _ = flash_with()
    model.constants = SimpleNamespace(config_clock_frequency="75000000")
    for name in ("cs", "phyconfig", "rxtx", "status"):
        setattr(model.regs, f"spiflash_mmap_master_{name}", getattr(model.regs, f"spiflash_master_{name}"))
    assert spi_flash.write_flash(tang_flash.get_flash(model), OPERATIONAL, 0)
    assert at(model, 0, len(OPERATIONAL)) == OPERATIONAL

def test_multi_word_registers_and_constants(tmp_path):
    # CSRs of more than 32 bits: the most significant word first.
    words = [0, 0x11, 0x22, 0]
    bar   = SimpleNamespace(words=words)
    reg   = spi_flash._BARReg(bar, 4, size=2)
    assert reg.read() == 0x11_0000_0022
    reg.write(0x5_0000_0006)
    assert words == [0, 5, 6, 0]

# Gateware -----------------------------------------------------------------------------------------

def test_spi_flash_option_adds_the_flash_and_reload_csrs(tmp_path):
    # In a fresh interpreter, see test_eth_ports._run_fresh.
    script = f"""
import importlib.util, json
spec   = importlib.util.spec_from_file_location("t", {str(ROOT / 'acorn_liteeth_nic.py')!r})
target = importlib.util.module_from_spec(spec)
spec.loader.exec_module(target)
from litex.soc.integration.builder import Builder
soc = target.BaseSoC(with_spi_flash=True)
Builder(soc, output_dir={str(tmp_path)!r}, csr_csv={str(tmp_path / 'csr.csv')!r}).build(run=False)
print(json.dumps(hasattr(target.BaseSoC(), "spiflash")))
"""
    r = subprocess.run([sys.executable, "-c", script], cwd=tmp_path, capture_output=True, text=True,
        env={**os.environ, "PYTHONPATH": str(ROOT)})
    assert r.returncode == 0, r.stderr[-2000:]
    assert json.loads(r.stdout.strip().splitlines()[-1]) is False
    csrs = (tmp_path / "csr.csv").read_text()
    for name in ("spiflash_master_cs", "spiflash_master_phyconfig", "spiflash_master_rxtx",
        "spiflash_master_status", "spiflash_phy_clk_divisor", "icap_addr", "icap_data",
        "icap_read", "icap_done", "reload_reconfig"):
        assert f"csr_register,{name}," in csrs, name
    verilog = (tmp_path / "gateware/sqrl_acorn.v").read_text()
    assert "STARTUPE2" in verilog
    assert "ICAPE2" in verilog
    # The flash pins of the platform, and the operational offset of its fallback image.
    xdc = (tmp_path / "gateware/sqrl_acorn.xdc").read_text()
    for pin in ("T19", "P22", "R22", "P21", "R21"):
        assert f"LOC {pin} " in xdc, pin
    tcl = (tmp_path / "gateware/sqrl_acorn.tcl").read_text()
    assert f"NEXT_CONFIG_ADDR 0x{acorn_flash.OPERATIONAL_OFFSET:08x}" in tcl
    assert f"USR_ACCESS 0x{acorn_flash.FLASH_ACCESS_ID:08x}" in tcl
    assert tcl.count("TIMER_CFG") == 1 and "TIMER_CFG 0x0007ef40" in tcl
