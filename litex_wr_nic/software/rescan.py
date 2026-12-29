#!/usr/bin/env python3

#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2024 Warsaw University of Technology
# Copyright (c) 2024 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import argparse
import subprocess

from __init__ import (get_pcie_device_driver, get_pcie_device_ids, remove_pcie_device,
    rescan_pcie_bus)

# Rescan Utilities ----------------------------------------------------------------------------------

# Driver: directory, PCI IDs of its boards.
DRIVERS = {
    "litex_nic" : ("litex_nic", [("0x10ee", "0xe021"), ("0x22c2", "0xe021")]),
    "litepcie"  : ("kernel",    [("0x10ee", "0x7021"), ("0x10ee", "0x7022"), ("0x10ee", "0x7024"),
        ("0x22c2", "0x1100")]),
}

def remove_driver(driver):
    print("Removing Driver...")
    subprocess.run(f"sudo rmmod {driver}", shell=True)

def remove_board_from_pcie_bus(device_ids):
    print("Removing Board from PCIe Bus...")
    for device_id in device_ids:
        if device_id:
            remove_pcie_device(device_id)

def rescan_bus():
    print("Rescanning PCIe Bus...")
    rescan_pcie_bus()

def load_driver(driver):
    print("Loading Driver...")
    subprocess.run(f"sudo sh -c 'cd {DRIVERS[driver][0]} && ./init.sh'", shell=True)

def get_loaded_drivers():
    with open("/proc/modules") as f:
        modules = [line.split()[0] for line in f]
    return [driver for driver in DRIVERS if driver in modules]

def get_device_ids():
    """Boards of both drivers: Linux still has the IDs of the previous image. The ones with another
    driver (LitePCIe designs with the same IDs) are left alone."""
    device_ids = [device_id for _, ids in DRIVERS.values() for vendor, device in ids
        for device_id in get_pcie_device_ids(vendor, device)]
    return [device_id for device_id in device_ids if get_pcie_device_driver(device_id) in [None, *DRIVERS]]

# Main ----------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description="FPGA PCIe rescan.")
    parser.add_argument("--driver", default="litex_nic", choices=list(DRIVERS),
        help="Driver to load (default: litex_nic; litepcie for SPEC-A7 and HyVision), next to the ones already loaded.")
    args = parser.parse_args()

    # PCIe Rescan and driver Remove/Reload.
    device_ids = get_device_ids()
    loaded     = get_loaded_drivers()
    for driver in DRIVERS:
        remove_driver(driver)
    remove_board_from_pcie_bus(device_ids)
    rescan_bus()
    for driver in DRIVERS: # The other driver too if it was loaded: its boards were also removed.
        if driver == args.driver or driver in loaded:
            load_driver(driver)

if __name__ == '__main__':
    main()
