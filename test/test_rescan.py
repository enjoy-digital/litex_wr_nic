#!/usr/bin/env python3
#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Olivier Hault
# SPDX-License-Identifier: BSD-2-Clause

"""Boards that software/rescan.py removes from the PCIe bus after an image change (mock lspci/sysfs)."""

import importlib.util
import os
import sys

import pytest

SOFTWARE = os.path.join(os.path.dirname(__file__), "..", "litex_wr_nic", "software")

@pytest.fixture
def rescan(monkeypatch):
    """rescan.py as run from its directory (it imports the package's __init__.py by this name)."""
    def load(name, module):
        spec = importlib.util.spec_from_file_location(module, os.path.join(SOFTWARE, name))
        mod  = importlib.util.module_from_spec(spec)
        monkeypatch.setitem(sys.modules, module, mod)
        spec.loader.exec_module(mod)
        return mod
    load("__init__.py", "__init__")
    return load("rescan.py", "rescan")

def test_boards_of_both_drivers(rescan, monkeypatch):
    boards = { # Address: vendor, device, driver.
        "01:00.0" : ("0x22c2", "0x1100", "litepcie"),
        "02:00.0" : ("0x10ee", "0x7021", None),
        "03:00.0" : ("0x10ee", "0xe021", "litex_nic"),
        "04:00.0" : ("0x10ee", "0xe021", "litex_nic"),
        "05:00.0" : ("0x10ee", "0x7021", "m2sdr"), # Not a NIC.
    }
    monkeypatch.setattr(rescan, "get_pcie_device_ids", lambda vendor, device:
        [address for address, board in boards.items() if board[:2] == (vendor, device)])
    monkeypatch.setattr(rescan, "get_pcie_device_driver", lambda address: boards[address][2])
    assert sorted(rescan.get_device_ids()) == ["01:00.0", "02:00.0", "03:00.0", "04:00.0"]

@pytest.mark.parametrize("loaded, driver, expected", [
    ([],                        "litex_nic", ["litex_nic"]),
    (["litex_nic"],             "litex_nic", ["litex_nic"]),
    (["litepcie"],              "litex_nic", ["litex_nic", "litepcie"]),
    (["litex_nic", "litepcie"], "litepcie",  ["litex_nic", "litepcie"]),
])
def test_loaded_drivers_come_back(rescan, monkeypatch, loaded, driver, expected):
    calls = []
    monkeypatch.setattr(sys, "argv", ["rescan.py", "--driver", driver])
    monkeypatch.setattr(rescan, "get_device_ids", lambda: ["01:00.0"])
    monkeypatch.setattr(rescan, "get_loaded_drivers", lambda: [] if calls else loaded) # Before the removal.
    for name in ["remove_driver", "remove_board_from_pcie_bus", "rescan_bus", "load_driver"]:
        monkeypatch.setattr(rescan, name, lambda *args, name=name: calls.append((name, *args)))
    rescan.main()
    assert [call[1] for call in calls if call[0] == "load_driver"] == expected
    assert calls.index(("remove_board_from_pcie_bus", ["01:00.0"])) < calls.index(("rescan_bus",))
