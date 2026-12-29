#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Olivier Hault
# SPDX-License-Identifier: BSD-2-Clause

"""Table of the registers and options of an image, read by the litex_nic driver when it starts.

One driver then runs on all the boards made for it (add_pcie_nic(driver="litex_nic")), whatever their registers, ports and link speeds: nothing of an
image is compiled in it. The table is in the identifier memory, after the identifier and its final 0, as
32-bit words (software/litex_nic/table.h is the driver side):

    magic, version << 16 | entries, entries (id << 24 | value), CRC32 of the previous words

The entries of a port follow its MAC entry. A driver ignores the ids it does not know and refuses another
version: a change that the older drivers can't ignore needs a new VERSION.
"""

import zlib

# PCI device ID of the boards of litex_nic, whatever the FPGA (Xilinx 10ee or Gowin 22c2 vendor ID): not one of the
# IDs of the LitePCIe designs (7021.., 1100), which the litepcie driver and other ones (e.g. m2sdr) take.
NIC_PCI_DEVICE_ID = 0xe021

MAGIC   = 0x4c4e4943 # "LNIC".
VERSION = 1

IDENTIFIER_LOCATION = 1   # CSR location of the identifier memory, the same on all the boards.
IDENTIFIER_WORDS    = 512 # One CSR page.

MAX_MACS = 4

# Entries --------------------------------------------------------------------------------------------

# Registers of the board.
BOARD_CSRS = {
    0x01: "ctrl_reset",
    0x02: "pcie_msi_enable",
    0x03: "pcie_msi_clear",  # Only with a single MSI.
    0x04: "pcie_msi_pba",    # Only with MSI-X.
    0x05: "uart_xover_rxtx",
    0x10: "ptm_requester_control",
    0x11: "ptm_requester_status",
    0x12: "ptm_requester_master_time",
    0x13: "ptm_requester_link_delay",
    0x14: "ptm_requester_t1_time",
    0x15: "ptm_requester_t4_time",
    0x18: "time_generator_control",
    0x19: "time_generator_write_time",
    0x1a: "time_generator_read_time",
    0x1b: "time_generator_time_inc",
}

# Name of the board, 3 characters per entry (first one in the low byte).
BOARD_NAME        = 0x20
BOARD_NAME_LENGTH = 30

# First entry of a port, with its number.
MAC = 0x40

# Constants of a port (ETHMACn_*).
MAC_CONSTANTS = {
    0x41: "SLOT_SIZE",
    0x42: "RX_SLOTS",
    0x43: "TX_SLOTS",
    0x44: "RX_INTERRUPT",
    0x45: "TX_INTERRUPT",
    0x46: "RX_RING",
    0x47: "RX_HEADER",
    0x48: "EVENTS",
    0x49: "LINK_SPEED", # Mb/s.
}
MAC_OPTIONS = [ # Not defined: 0.
    "RX_RING", "RX_HEADER", "EVENTS",
]

# Registers of a port (ethmacn_*). The last ones are only there with the events, link_status when the PHY
# reports its link.
MAC_CSRS = {
    0x50: "sram_writer_errors",
    0x51: "sram_writer_enable",
    0x52: "sram_writer_pending_slots",
    0x53: "sram_writer_pending_length",
    0x54: "sram_writer_pending_clear",
    0x55: "sram_writer_pcie_host_addrs",
    0x56: "sram_reader_ready",
    0x57: "sram_reader_pending_slots",
    0x58: "sram_reader_pending_clear",
    0x59: "sram_reader_slot",
    0x5a: "sram_reader_length",
    0x5b: "sram_reader_pcie_host_addrs",
    0x5c: "sram_reader_start",
    0x5d: "sram_reader_level",
    0x5e: "link_status",
    0x60: "sram_reader_command",
    0x61: "sram_events_enable",
    0x62: "sram_events_status_addr",
    0x63: "sram_events_rx_arm",
    0x64: "sram_events_tx_arm",
    0x65: "sram_events_rx_usecs",
    0x66: "sram_events_rx_frames",
    0x67: "sram_events_tx_count",
}
MAC_EVENTS_CSRS   = 0x60 # First id.
MAC_OPTIONAL_CSRS = ["link_status"]

# Fields that the driver has as constants: offsets.
FIELDS = {
    "ptm_requester_control"  : {"enable": 0, "trigger": 1},
    "ptm_requester_status"   : {"valid": 0, "busy": 1},
    "time_generator_control" : {"enable": 0, "read": 1, "write": 2, "sync_enable": 3},
}
MAC_FIELDS = {
    "link_status" : {"up": 0, "full_duplex": 1, "autoneg": 2, "speed": 16},
}

# Table ----------------------------------------------------------------------------------------------

def get_csr_addresses(csr_regions):
    """Address of the registers by name, with a check of the fields that the driver uses."""
    addresses = {}
    for region_name, region in csr_regions.items():
        if not isinstance(region.obj, list): # Memory.
            continue
        address = region.origin
        for csr in region.obj:
            name = f"{region_name}_{csr.name}"
            addresses[name] = address
            fields = FIELDS.get(name) or (MAC_FIELDS.get(csr.name) if region_name.startswith("ethmac") else None)
            if fields:
                offsets = {field.name: field.offset for field in csr.fields.fields}
                for field, offset in fields.items():
                    if offsets.get(field) != offset:
                        raise ValueError(f"{name}: the driver has the field {field} at {offset}.")
            address += (csr.size + region.busword - 1)//region.busword*4
    return addresses

def get_driver_entries(csr_regions, constants):
    """Entries of an image, None without PCIe Ethernet port."""
    addresses = get_csr_addresses(csr_regions)
    macs      = [n for n in range(MAX_MACS + 1) if f"ethmac{n}_sram_writer_enable" in addresses]
    if not macs or "pcie_msi_enable" not in addresses:
        return None
    if len(macs) > MAX_MACS:
        raise ValueError(f"The driver supports {MAX_MACS} Ethernet ports.")
    entries = [(id, addresses[name]) for id, name in BOARD_CSRS.items() if name in addresses]
    board   = constants["CONFIG_PLATFORM_NAME"].encode()
    if len(board) > BOARD_NAME_LENGTH:
        raise ValueError(f"Board name of more than {BOARD_NAME_LENGTH} characters.")
    entries += [(BOARD_NAME, int.from_bytes(board[n:n + 3], "little")) for n in range(0, len(board), 3)]
    for n in macs:
        entries.append((MAC, n))
        for id, name in MAC_CONSTANTS.items():
            value = constants.get(f"ETHMAC{n}_{name}", 0 if name in MAC_OPTIONS else None)
            if value is None:
                raise ValueError(f"ETHMAC{n}_{name} is not defined.")
            entries.append((id, int(value)))
        for id, name in MAC_CSRS.items():
            if name in MAC_OPTIONAL_CSRS and f"ethmac{n}_{name}" not in addresses:
                continue
            if id < MAC_EVENTS_CSRS or constants.get(f"ETHMAC{n}_EVENTS", 0):
                entries.append((id, addresses[f"ethmac{n}_{name}"]))
    return entries

def get_driver_table(entries):
    """Words of the table."""
    words = [MAGIC, VERSION << 16 | len(entries)]
    for id, value in entries:
        if not 0 <= value < 2**24:
            raise ValueError(f"Entry {id:#x} of the driver table: {value:#x} does not fit in 24 bits.")
        words.append(id << 24 | value)
    crc = zlib.crc32(b"".join(word.to_bytes(4, "little") for word in words))
    return words + [crc]

# SoC ------------------------------------------------------------------------------------------------

def reserve_driver_table(soc):
    """Widen the identifier memory: the table is only known once the SoC is finalized."""
    soc.identifier.mem.width = 32
    soc.identifier.mem.depth = IDENTIFIER_WORDS

def set_driver_table(soc):
    """Write the table of a finalized SoC after its identifier."""
    entries = get_driver_entries(soc.csr_regions, soc.constants)
    if entries is None:
        return
    # What the driver relies on to find and read the table.
    if (soc.csr_regions["identifier_mem"].origin != IDENTIFIER_LOCATION*soc.csr.paging or
        IDENTIFIER_LOCATION*soc.csr.paging != 0x800):
        raise ValueError("The driver needs the identifier memory at 0x800.")
    if (soc.csr.data_width, soc.csr.alignment, soc.csr.ordering) != (32, 32, "big"):
        raise ValueError("The driver needs 32-bit big ordering CSRs.")
    init  = soc.identifier.mem.init
    words = init[:init.index(0) + 1] + get_driver_table(entries)
    if len(words) > IDENTIFIER_WORDS:
        raise ValueError(f"The identifier and the driver table need {len(words)} words ({IDENTIFIER_WORDS} max).")
    init[:] = words
