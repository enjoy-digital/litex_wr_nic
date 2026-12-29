#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""tools/tang_flash.py over PCIe, with a stand-in for the flash: the board has a single boot image."""

import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import tang_flash

IMAGE = (b"\xff"*34 + bytes.fromhex("a5c3060000000001081b100000000000") + bytes(range(256))*4400 +
    bytes.fromhex("0a0000000000354fffffffffffffffff08000000") + b"\xff"*10)

class Flash:
    def __init__(self, jedec=tang_flash.FLASH_ID, fail=False):
        self.mem, self.jedec, self.fail = bytearray(b"\x00"*0x200000), jedec, fail
        self.erased = []
    def jedec_id(self):
        return self.jedec
    def erase_block(self, addr):
        self.mem[addr:addr + 0x10000] = b"\xff"*0x10000
        self.erased.append(addr)
    def program_page(self, addr, data):
        if self.fail:
            raise ConnectionError("the board does not answer (link down)")
        self.mem[addr:addr + len(data)] = data
    def read(self, addr, size):
        return bytes(self.mem[addr:addr + size])

def run(monkeypatch, tmp_path, flash, *options, data=IMAGE, back=True):
    image = tmp_path / "project.bin"
    image.write_bytes(data)
    bus = SimpleNamespace(regs=SimpleNamespace(reload_reconfig=None), close=lambda: None)
    monkeypatch.setattr(tang_flash, "PCIeBAR", lambda *args: bus)
    monkeypatch.setattr(tang_flash, "get_flash", lambda bus: flash)
    monkeypatch.setattr(tang_flash, "reload_pcie", lambda *args: back)
    monkeypatch.setattr(sys, "argv", ["tang_flash.py", "--pcie", "none", "--csr-csv", "x", "--bin", str(image), *options])
    tang_flash.main()

def test_the_image_is_written(monkeypatch, tmp_path):
    flash = Flash()
    run(monkeypatch, tmp_path, flash, "--reload")
    assert flash.mem[:len(IMAGE)] == IMAGE

@pytest.mark.parametrize("data", [b"", b"\xff"*len(IMAGE), IMAGE[:-100], IMAGE[:5000],
    IMAGE.replace(bytes.fromhex("0001081b"), bytes.fromhex("0001281b"))], ids=len)
def test_other_files_are_refused_before_any_write(monkeypatch, tmp_path, data):
    flash = Flash()
    with pytest.raises(SystemExit, match="nothing written"):
        run(monkeypatch, tmp_path, flash, data=data)
    assert flash.erased == []

def test_another_flash_id_is_refused_before_any_write(monkeypatch, tmp_path):
    flash = Flash(jedec=0xf7a00c) # As read with a clock too fast.
    with pytest.raises(SystemExit, match="nothing written"):
        run(monkeypatch, tmp_path, flash)
    assert flash.erased == []

def test_no_reload_without_a_verified_image(monkeypatch, tmp_path):
    flash = Flash()
    with pytest.raises(SystemExit):
        run(monkeypatch, tmp_path, flash, "--reload", "--no-verify")
    assert flash.erased == []
    with pytest.raises(SystemExit, match="NO VALID BOOT IMAGE"):
        run(monkeypatch, tmp_path, Flash(fail=True), "--reload")

def test_a_board_that_does_not_come_back_is_an_error(monkeypatch, tmp_path):
    with pytest.raises(SystemExit, match="did not come back"):
        run(monkeypatch, tmp_path, Flash(), "--reload", back=False)
