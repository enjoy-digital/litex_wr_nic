#!/usr/bin/env python3

#
# This file is part of LiteX-WR-NIC.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Write the Tang Mega 138K Pro SPI flash through the running design, over UARTBone or PCIe.

For a dock in a PCIe slot, where JTAG does not work (A5-A8) and JTAG-SPI flash writes corrupt the
flash. Needs an image built with tang_mega_138k_pro_liteeth_nic.py --with-spi-flash.

Over UARTBone, with a litex_server on the dock's UART:

    litex_server --uart --uart-port /dev/ttyUSBx --uart-baudrate 115200
    python3 tools/tang_flash.py --csr-csv build/<image>/csr.csv --bin <image>/gateware/impl/pnr/project.bin

Over PCIe, on the host the dock is plugged in (root, BAR0 through sysfs, the NIC driver can stay
loaded while writing), with spi_flash.py next to this file:

    python3 tools/tang_flash.py --pcie 0000:01:00.0 --csr-csv build/<image>/csr.csv --bin <image>/gateware/impl/pnr/project.bin

Erases the 64 KB blocks covering the file (master CSRs), programs it (UART: through the memory-mapped
window with LiteSPI mmap writes; PCIe: page programs with the master CSRs, as BAR0 only maps the
CSRs), then reads it back. The new image runs after the SoM RESET key, a power cycle or, with
--reload and an image that has the reconfig CSR, right after the verify (the design pulls
RECONFIG_N low). Over UART, unload the driver and remove the device first, then rescan once the
new image runs. Over PCIe, unload the driver first: the tool writes the reconfig CSR, removes the
device before the delayed reload, then rescans the bus.
"""

import argparse
import math
import os
import sys
import time
import zlib

from spi_flash import BLOCK_SIZE, PCIeBAR, SPIFlash, Uninterrupted, reload_pcie, write_flash

FLASH_MMAP   = 0x4000_0000
FLASH_SIZE   = 16*1024*1024
BURST_WORDS  = 128
STEP_SIZE    = 4096
FLASH_ID     = 0xef4018 # W25Q128.

# Gowin bitstream (project.bin) of a GW5AST-138: sync word and IDCODE command, in the first 64 bytes,
# then last command, before the padding.
BITSTREAM_START = bytes.fromhex("a5c3" "06000000" "0001081b")
BITSTREAM_END   = bytes.fromhex("ffffffff" "08000000")

NO_BOOT_IMAGE = ("THE FLASH HAS NO VALID BOOT IMAGE: do not power cycle or reload the board, run the "
    "same command again")

def check_image(data):
    """The flash has one image: refuse a file that the FPGA would not load."""
    if BITSTREAM_START not in data[:64]:
        raise ValueError("not a bitstream for the Tang Mega 138K Pro (Gowin project.bin)")
    if len(data) < 1024*1024 or not data.rstrip(b"\xff").endswith(BITSTREAM_END):
        raise ValueError("incomplete bitstream")

def check_flash_id(flash):
    """The reads are also what verifies the image: no write with a flash that does not answer well."""
    jid = flash.jedec_id()
    print(f"JEDEC ID 0x{jid:06x}")
    if jid != FLASH_ID:
        sys.exit(f"Unexpected SPI flash answer (0x{FLASH_ID:06x} expected), nothing written.")

def get_flash(bus):
    """Not faster than 7.5 MHz: 12.5 MHz reads one bit early (JEDEC ID 0xf7a00c for 0xef4018)."""
    sys_clk_freq = int(getattr(bus.constants, "config_clock_frequency", 75e6))
    divisor      = max(4, math.ceil(sys_clk_freq/(2*7.5e6)) - 1)
    return SPIFlash(bus, name="spiflash_mmap", divisor=divisor)

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--csr-csv", required=True,  help="csr.csv of the running image.")
    parser.add_argument("--bin",     required=True,  help="Raw bitstream for the flash (Gowin project.bin).")
    parser.add_argument("--offset",  default="0",    help="Flash offset (default: 0).")
    parser.add_argument("--port",    default=1234, type=int, help="litex_server port.")
    parser.add_argument("--pcie",    default=None,
        help="Over PCIe instead of UARTBone: the dock's PCI address (e.g. 0000:01:00.0), as root.")
    parser.add_argument("--no-verify", action="store_true", help="Skip the read-back.")
    parser.add_argument("--reload",    action="store_true",
        help="Reload the FPGA from the flash once written (reconfig CSR of the running image).")
    args = parser.parse_args()
    if args.reload and args.no_verify:
        parser.error("--reload needs the read-back (without --no-verify).")

    data   = open(args.bin, "rb").read()
    try:
        check_image(data)
    except ValueError as e:
        sys.exit(f"{args.bin}: {e}, nothing written.")
    offset = int(args.offset, 0)
    data  += b"\xff"*((-len(data)) % 4)
    assert offset % BLOCK_SIZE == 0 and offset + len(data) <= FLASH_SIZE

    if args.pcie is not None:
        return flash_pcie(args, data, offset)

    from litex import RemoteClient # UARTBone only (the PCIe path needs no LiteX on the host).

    def connect():
        bus = RemoteClient(port=args.port, csr_csv=args.csr_csv, timeout=30.0, raise_on_timeout=True)
        bus.open()
        return bus, get_flash(bus)
    bus, flash = connect()
    check_flash_id(flash)
    if args.reload and not hasattr(bus.regs, "reload_reconfig"):
        sys.exit("The running image has no reload_reconfig register: write without --reload, then "
            "press the SoM RESET key.")
    try:
        with Uninterrupted():
            bus, ok = write_uart(connect, bus, flash, data, offset, verify=not args.no_verify)
    except Exception as e:
        sys.exit(f"Error: {e}. {NO_BOOT_IMAGE}.")
    if not ok:
        sys.exit(f"{NO_BOOT_IMAGE}.")
    if args.reload:
        print("Reloading the FPGA from the flash.")
        try:
            bus.regs.reload_reconfig.write(0xac)
        except Exception:
            pass # The link drops as the FPGA reconfigures.
    bus.close()

def write_uart(connect, bus, flash, data, offset, verify):
    """Write over UARTBone. Returns the bus (reconnected after timeouts) and whether the read-back is
    the same."""
    blocks = range(offset, offset + len(data), BLOCK_SIZE)
    t = time.time()
    for i, addr in enumerate(blocks):
        flash.erase_block(addr)
        print(f"\rErase {i + 1}/{len(blocks)}", end="", flush=True)
    print(f" ({time.time() - t:.0f} s)")

    # Program in 4 KB steps, each ended by a register read (the writes then never queue deep in
    # the UART path); after a timeout, reconnect and resume from the last completed step
    # (programming the same bytes again does not change NOR flash).
    t   = time.time()
    pos = 0
    retries = 0
    while pos < len(data):
        try:
            bus.regs.spiflash_mmap_mmap_write_config.write(1)
            while pos < len(data):
                step = data[pos:pos + STEP_SIZE]
                for sub in range(0, len(step), 4*BURST_WORDS):
                    chunk = step[sub:sub + 4*BURST_WORDS]
                    bus.write(FLASH_MMAP + offset + pos + sub,
                        [int.from_bytes(chunk[i:i + 4], "big") for i in range(0, len(chunk), 4)])
                bus.regs.ctrl_scratch.read() # Barrier.
                pos += len(step)
                if (pos // STEP_SIZE) % 32 == 0:
                    print(f"\rProgram {pos*100//len(data)}%", end="", flush=True)
            bus.regs.spiflash_mmap_mmap_write_config.write(0)
        except (TimeoutError, OSError) as e:
            retries += 1
            if retries > 10:
                raise
            print(f"\nTimeout at 0x{offset + pos:06x} ({e}), reconnecting", flush=True)
            try:
                bus.close()
            except Exception:
                pass
            time.sleep(5)
            bus, flash = connect()
    print(f"\rProgram 100% ({time.time() - t:.0f} s, {retries} retries)")

    ok = True
    if verify:
        t = time.time()
        back = bytearray()
        for pos in range(0, len(data), 4*BURST_WORDS):
            n = min(BURST_WORDS, (len(data) - pos)//4)
            for w in bus.read(FLASH_MMAP + offset + pos, n, burst="incr"):
                back += w.to_bytes(4, "big")
        ok = bytes(back) == data
        print(f"Verify {'OK' if ok else 'FAILED'}: CRC32 file 0x{zlib.crc32(data):08x}, "
              f"flash 0x{zlib.crc32(bytes(back)):08x} ({time.time() - t:.0f} s)")
    return bus, ok

def flash_pcie(args, data, offset):
    bdf = args.pcie
    if args.reload and os.path.exists(f"/sys/bus/pci/devices/{bdf}/driver"):
        sys.exit(f"--reload: unload the NIC driver first ({bdf} is bound to a driver).")
    bus   = PCIeBAR(bdf, args.csr_csv)
    flash = get_flash(bus)
    if args.reload and not hasattr(bus.regs, "reload_reconfig"):
        sys.exit("The running image has no reload_reconfig register: write without --reload, then "
            "press the SoM RESET key.")
    check_flash_id(flash)

    try:
        with Uninterrupted():
            ok = write_flash(flash, data, offset, verify=not args.no_verify)
    except Exception as e:
        sys.exit(f"Error: {e}. {NO_BOOT_IMAGE}.")
    if not ok:
        sys.exit(f"{NO_BOOT_IMAGE}.")

    if args.reload:
        print("Reloading the FPGA from the flash.")
        if not reload_pcie(bus, bdf):
            sys.exit("The board did not come back on PCIe: rescan the bus again (echo 1 > "
                "/sys/bus/pci/rescan), check it over UARTBone, or press the SoM RESET key.")
        return
    bus.close()

if __name__ == "__main__":
    main()
