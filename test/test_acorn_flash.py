#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""SPI flash updates of the Acorn over PCIe: the --with-spi-flash gateware and tools/acorn_flash.py
against a simulated flash."""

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
import tang_flash

IDCODE = 0x13636093 # XC7A200T, silicon revision 1.

# Bitstreams ---------------------------------------------------------------------------------------

def bitstream(wbstar=0, iprog=False, timer=0x4001fbd0, idcode=0x03636093, size=70000):
    """Header as Vivado writes it (see sqrl_acorn_{operational,fallback}.bin), then a payload."""
    words = [0xaa995566, 0x20000000, 0x3003e001, 0x26b, 0x30008001, 0x12, 0x20000000,
        0x30022001, timer, 0x30020001, wbstar, 0x30008001, 0xf if iprog else 0, 0x20000000,
        0x30008001, 0x7, 0x20000000, 0x20000000, 0x30026001, 0, 0x30012001, 0x02223fe5,
        0x3001c001, 0, 0x30018001, idcode, 0x30008001, 0x9]
    header = b"\xff"*32 + bytes.fromhex("000000bb11220044") + b"\xff"*8 + struct.pack(f">{len(words)}I", *words)
    return header + bytes((7*i) & 0xff for i in range(size - len(header)))

OPERATIONAL = bitstream()
FALLBACK    = bitstream(wbstar=0x400000, iprog=True)
PLAIN       = bitstream(timer=0)

def test_parse_bitstream():
    assert acorn_flash.parse_bitstream(FALLBACK) == dict(
        iprog=True, wbstar=0x400000, timer=0x4001fbd0, idcode=0x03636093)
    assert not acorn_flash.parse_bitstream(OPERATIONAL)["iprog"]
    for data in (b"\xff"*4096, b"\x00\x09" + OPERATIONAL, b""): # Blank, .bit header, empty.
        with pytest.raises(acorn_flash.BitstreamError):
            acorn_flash.parse_bitstream(data)
    assert acorn_flash.describe(b"\xff"*1024) == "blank"
    assert "0x400000" in acorn_flash.describe(FALLBACK)
    assert "plain" in acorn_flash.describe(PLAIN)

@pytest.mark.parametrize("data, fallback, match", [
    (PLAIN,                         False, "not an operational"),
    (FALLBACK,                      False, "not an operational"),
    (OPERATIONAL,                   True,  "not a fallback"),
    (bitstream(idcode=0x03631093),  False, "IDCODE"),
    (bitstream(size=0x400001),      False, "bytes"),
])
def test_check_image_refuses(data, fallback, match):
    with pytest.raises(acorn_flash.BitstreamError, match=match):
        acorn_flash.check_image(data, IDCODE, fallback)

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
    WREN needed), 32-bit or shorter transfers with CS held."""
    def __init__(self, size=0x800000, jedec=0x010219, status=0):
        self.mem    = bytearray(b"\xff"*size)
        self.jedec  = jedec
        self.sr     = status
        self.wel    = False
        self.rx     = []
        self.stream = b""
        self.len    = 0
        self.erases = []
        self.corrupt = None # Address of a byte that does not program.
        self.regs = SimpleNamespace(
            spiflash_phy_clk_divisor  = Reg(write=lambda v: None),
            spiflash_master_cs        = Reg(write=self.cs),
            spiflash_master_phyconfig = Reg(write=lambda v: setattr(self, "len", v & 0xff)),
            spiflash_master_rxtx      = Reg(read=lambda: self.rx.pop(0), write=self.xfer),
            spiflash_master_status    = Reg(read=lambda: 0b01 | (0b10 if self.rx else 0)),
        )

    def cs(self, value):
        if value:
            self.stream = b""
            return
        cmd, addr = self.stream[:1], int.from_bytes(self.stream[1:4], "big")
        if cmd == b"\x06":
            self.wel = True
        elif cmd == b"\xd8":
            assert self.wel and len(self.stream) == 4
            addr &= ~0xffff
            self.mem[addr:addr + 0x10000] = b"\xff"*0x10000
            self.erases.append(addr)
            self.wel = False
        elif cmd == b"\x02":
            data = self.stream[4:]
            assert self.wel and (addr % 256) + len(data) <= 256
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
            if cmd == 0x9f and 1 <= pos <= 3:
                out[i] = self.jedec.to_bytes(3, "big")[pos - 1]
            elif cmd == 0x05 and pos >= 1:
                out[i] = self.sr | (self.wel << 1)
            elif cmd == 0x03 and pos >= 4:
                out[i] = self.mem[addr + pos - 4]
        self.rx.append(int.from_bytes(out, "big"))

def flash_with(**kwargs):
    model = FlashModel(**kwargs)
    return model, acorn_flash.AcornFlash(model)

def test_check_reads_the_id_and_the_protection():
    assert flash_with()[1].check() == 0x010219
    for jedec in (0, 0xffffff, 0x01020c):
        with pytest.raises(RuntimeError, match="JEDEC"):
            flash_with(jedec=jedec)[1].check()
    with pytest.raises(RuntimeError, match="protected"):
        flash_with(status=0b00100)[1].check()

def test_update_only_writes_the_operational_region():
    model, flash = flash_with()
    model.mem[:len(FALLBACK)] = FALLBACK
    model.mem[0x400000:0x400000 + 0x20000] = b"\x00"*0x20000 # Previous image.
    acorn_flash.update(flash, IDCODE, operational=OPERATIONAL)
    assert model.mem[0x400000:0x400000 + len(OPERATIONAL)] == OPERATIONAL
    assert model.mem[:len(FALLBACK)] == FALLBACK
    assert model.erases == [0x400000, 0x410000]

@pytest.mark.parametrize("at_0", [b"", PLAIN])
def test_update_needs_a_fallback_image(at_0):
    model, flash = flash_with()
    model.mem[:len(at_0)] = at_0
    with pytest.raises(acorn_flash.BitstreamError, match="no fallback image at 0"):
        acorn_flash.update(flash, IDCODE, operational=OPERATIONAL)
    assert model.erases == []

def test_install_writes_the_fallback_image_last():
    model, flash = flash_with()
    model.mem[:len(PLAIN)] = PLAIN
    acorn_flash.update(flash, IDCODE, operational=OPERATIONAL, fallback=FALLBACK)
    assert model.erases == [0x400000, 0x410000, 0x000000, 0x010000]
    assert model.mem[:len(FALLBACK)] == FALLBACK
    assert model.mem[0x400000:0x400000 + len(OPERATIONAL)] == OPERATIONAL

def test_a_bad_operational_write_leaves_the_boot_image():
    model, flash = flash_with()
    model.mem[:len(PLAIN)] = PLAIN
    model.corrupt = 0x400000 + 5001
    with pytest.raises(RuntimeError, match="read-back differs"):
        acorn_flash.update(flash, IDCODE, operational=OPERATIONAL, fallback=FALLBACK)
    assert model.mem[:len(PLAIN)] == PLAIN

def test_bad_files_are_refused_before_any_write():
    model, flash = flash_with()
    with pytest.raises(acorn_flash.BitstreamError):
        acorn_flash.update(flash, IDCODE, operational=OPERATIONAL, fallback=OPERATIONAL)
    assert model.erases == []

def test_tang_flash_shares_the_write_and_reload_helpers():
    assert acorn_flash.write_flash is tang_flash.write_flash
    assert acorn_flash.reload_pcie is tang_flash.reload_pcie

# Gateware -----------------------------------------------------------------------------------------

def test_spi_flash_option_adds_the_flash_and_reload_csrs(tmp_path):
    # In a fresh interpreter, see test_tang_liteeth_nic._run_fresh.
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
