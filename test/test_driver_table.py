#!/usr/bin/env python3
#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Olivier Hault
# SPDX-License-Identifier: BSD-2-Clause

"""Table of the registers and options of an image, from the build to the kernel driver's parser."""

import json
import os
import re
import shutil
import subprocess
import sys
import zlib

import pytest

from litex.soc.interconnect.csr import CSRField, CSRStatus, CSRStorage
from litex.soc.integration.export import get_csr_header
from litex.soc.integration.soc import SoCCSRRegion

from litex_wr_nic.gateware import driver_table
from litex_wr_nic.gateware.driver_table import (BOARD_CSRS, BOARD_NAME, FIELDS, IDENTIFIER_WORDS, MAC,
    MAC_CONSTANTS, MAC_CSRS, MAC_EVENTS_CSRS, MAC_FIELDS, MAC_OPTIONAL_CSRS, NIC_PCI_DEVICE_ID, get_driver_entries,
    get_driver_table)

KERNEL = os.path.join(os.path.dirname(__file__), "..", "litex_wr_nic", "software", "litex_nic")
OLDER  = os.path.join(KERNEL, "..", "kernel")

needs_gcc = pytest.mark.skipif(shutil.which("gcc") is None, reason="gcc not installed")

def read_kernel(name):
    with open(os.path.join(KERNEL, name)) as f:
        return f.read()

# Same ids on both sides -----------------------------------------------------------------------------

def test_ids_are_the_same_in_the_driver():
    table = read_kernel("table.h")
    def entries(macro):
        return {int(id, 0): (name, flags) for id, name, flags in
            re.findall(rf"^\t{macro}\((0x\w+), (\w+), +(.+)\),$", table, re.M)}
    board, params, csrs = entries("BOARD_REG"), entries("MAC_PARAM"), entries("MAC_REG")
    assert {id: name         for id, (name, _) in board.items()}  == BOARD_CSRS
    assert {id: name.upper() for id, (name, _) in params.items()} == MAC_CONSTANTS
    assert {id: name         for id, (name, _) in csrs.items()}   == MAC_CSRS
    for id, (name, flags) in csrs.items():
        if name in MAC_OPTIONAL_CSRS:
            assert flags == "0", name
        else:
            assert ("EVENTS" if id >= MAC_EVENTS_CSRS else "REQUIRED") in flags, name
    for name, value in [
        ("LITEX_NIC_IDENTIFIER_WORDS",  IDENTIFIER_WORDS),
        ("LITEX_NIC_IDENTIFIER_ADDR",   driver_table.IDENTIFIER_LOCATION*0x800),
        ("LITEX_NIC_TABLE_MAGIC",       driver_table.MAGIC),
        ("LITEX_NIC_TABLE_VERSION",     driver_table.VERSION),
        ("LITEX_NIC_TABLE_BOARD_NAME",  BOARD_NAME),
        ("LITEX_NIC_BOARD_NAME_LENGTH", driver_table.BOARD_NAME_LENGTH),
        ("LITEX_NIC_TABLE_MAC",         MAC),
        ("LITEETH_MAX_MACS",           driver_table.MAX_MACS)]:
        assert int(re.search(rf"#define {name} +(\w+)", table)[1], 0) == value, name

def test_driver_has_no_register_of_an_image():
    for name in ["main.c", "table.h", "liteuart.c"]:
        source = read_kernel(name)
        assert not re.search(r"\bCSR_\w+_(ADDR|BASE|OFFSET)\b", source), name
        assert not re.search(r'#include "(csr|soc|mem)\.h"', source), name

def test_fields_are_the_same_in_the_driver():
    main = read_kernel("main.c")
    for csr, prefix in [("ptm_requester_control", "PTM_CONTROL"), ("ptm_requester_status", "PTM_STATUS"),
        ("time_generator_control", "TIME_CONTROL")]:
        for field, offset in FIELDS[csr].items():
            assert re.search(rf"#define {prefix}_{field.upper()} +\(1 << {offset}\)", main), field
    for field, offset in MAC_FIELDS["link_status"].items():
        value = rf"\(s\) +\(\(s\) >> {offset}\)" if field == "speed" else rf" +\(1 << {offset}\)"
        assert re.search(rf"#define LINK_STATUS_{field.upper()}{value}", main), field

# Parser of the driver -------------------------------------------------------------------------------

@pytest.fixture(scope="module")
def parse(tmp_path_factory):
    """parse(words, bar0_size): what the driver gets from the identifier memory."""
    path   = tmp_path_factory.mktemp("table")
    source = read_kernel("main.c")
    crc    = source[source.index("static uint32_t litex_nic_table_crc"):source.index('#include "table.h"')]
    def show(struct, names, suffix=""):
        return "".join(f'\tprintf("\\"{name}\\": %u, ", {struct}.{name}{suffix});\n' for name in names)
    (path / "parse.c").write_text(f"""
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define ARRAY_SIZE(a) (sizeof(a)/sizeof((a)[0]))
typedef uint8_t  u8;
typedef uint32_t __le32;
#define cpu_to_le32(v) (v)
static uint32_t crc32_le(uint32_t crc, const u8 *data, size_t length)
{{
	while (length--) {{
		crc ^= *data++;
		for (int i = 0; i < 8; i++)
			crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320 : 0);
	}}
	return crc;
}}
{crc}
#include "table.h"
int main(void)
{{
	struct {{ uint32_t words[LITEX_NIC_IDENTIFIER_WORDS]; }} memory;
	struct litex_nic_board board;
	const char *error;
	unsigned int bar0_size;

	if (scanf("%u", &bar0_size) != 1)
		return 1;
	for (int i = 0; i < LITEX_NIC_IDENTIFIER_WORDS; i++)
		if (scanf("%u", &memory.words[i]) != 1)
			return 1;
	error = litex_nic_table_parse(memory.words, bar0_size, &board);
	if (error) {{
		printf("{{\\"error\\": \\"%s\\"}}", error);
		return 0;
	}}
	printf("{{\\"name\\": \\"%s\\", ", board.name);
{show("board.csrs", BOARD_CSRS.values())}
	printf("\\"macs\\": [");
	for (int i = 0; i < board.num_macs; i++) {{
		printf("%s{{", i ? ", " : "");
{show("board.macs[i]", [name.lower() for name in MAC_CONSTANTS.values()])}
{show("board.macs[i].csrs", MAC_CSRS.values(), "_addr")}
		printf("\\"end\\": 0}}");
	}}
	printf("]}}");
	return 0;
}}
""")
    subprocess.run(["gcc", "-Wall", "-Werror", "-fsanitize=address,undefined", "-fno-sanitize-recover", "-I", KERNEL,
        "-o", "parse", "parse.c"], cwd=path, check=True)
    def run(words, bar0_size=0x20000):
        words  = list(words) + [0]*(IDENTIFIER_WORDS - len(words))
        result = subprocess.run([path / "parse"], input=" ".join(str(word) for word in [bar0_size, *words]),
            capture_output=True, text=True, check=True)
        return json.loads(result.stdout)
    return run

NO_REG = 0xffffffff

def get_header(soc):
    return get_csr_header(soc.csr_regions, soc.constants, with_csr_base_define=False, with_access_functions=False)

def check_board(board, header, constants):
    """The driver has the addresses of csr.h and the constants of soc.h."""
    csrs   = {name.lower(): int(address, 0) for name, address in
        re.findall(r"#define CSR_(\w+)_ADDR \(?(?:CSR_BASE \+ )?(0x[0-9a-fA-F]+)L?\)?", header)}
    assert "ctrl_reset" in csrs
    assert board["name"] == constants["CONFIG_PLATFORM_NAME"]
    for name in BOARD_CSRS.values():
        assert board[name] == csrs.get(name, NO_REG), name
    assert len(board["macs"]) == sum(name.endswith("sram_writer_enable") for name in csrs)
    for n, mac in enumerate(board["macs"]):
        for name in MAC_CONSTANTS.values():
            assert mac[name.lower()] == int(constants.get(f"ETHMAC{n}_{name}", 0)), name
        for id, name in MAC_CSRS.items():
            events = id < MAC_EVENTS_CSRS or mac["events"]
            if name in MAC_OPTIONAL_CSRS:
                assert mac[name] == csrs.get(f"ethmac{n}_{name}", NO_REG), name
            else:
                assert mac[name] == (csrs[f"ethmac{n}_{name}"] if events else NO_REG), name

# Fake images ----------------------------------------------------------------------------------------

class Image:
    def __init__(self, macs=2, events=1, speed=10000, offset=0, name="board", ptm=False, link=True):
        self.constants   = {"CONFIG_PLATFORM_NAME": name}
        self.csr_regions = {
            "ethphy0"  : SoCCSRRegion(0x0000 + offset, 32, [CSRStatus(name="status")]),
            "ctrl"     : SoCCSRRegion(0x1000 + offset, 32, [CSRStorage(name="reset")]),
            "pcie_msi" : SoCCSRRegion(0x4800 + offset, 32, [CSRStorage(32, name="enable"), CSRStorage(32, name="clear")]),
        }
        if ptm:
            self.csr_regions["ptm_requester"] = SoCCSRRegion(0x6000, 32, [
                CSRStorage(name="control", fields=[CSRField("enable"), CSRField("trigger")]),
                CSRStatus(name="status",   fields=[CSRField("valid"), CSRField("busy")]),
                CSRStatus(64, name="master_time"), CSRStatus(name="link_delay"),
                CSRStatus(64, name="t1_time"), CSRStatus(64, name="t4_time")])
            self.csr_regions["time_generator"] = SoCCSRRegion(0x6800, 32, [
                CSRStorage(name="control", fields=[CSRField(name) for name in FIELDS["time_generator_control"]]),
                CSRStatus(64, name="read_time"), CSRStorage(64, name="write_time"), CSRStorage(32, name="time_inc")])
        for n in range(macs):
            names = [name for id, name in MAC_CSRS.items()
                if (events or id < MAC_EVENTS_CSRS) and name not in MAC_OPTIONAL_CSRS]
            self.csr_regions[f"ethmac{n}"] = SoCCSRRegion(0x8000 + 0x800*n + offset, 32,
                [CSRStatus(40, name="other")] + [CSRStorage(32*16 if name.endswith(("host_addrs", "_length")) else 1,
                name=name) for name in names] + ([CSRStatus(name="link_status", fields=[
                CSRField(name, size=16 if name == "speed" else 1, offset=offset)
                for name, offset in MAC_FIELDS["link_status"].items()])] if link else []))
            self.constants.update({f"ETHMAC{n}_SLOT_SIZE": 2048, f"ETHMAC{n}_RX_SLOTS": 16, f"ETHMAC{n}_TX_SLOTS": 8,
                f"ETHMAC{n}_RX_INTERRUPT": 2*n, f"ETHMAC{n}_TX_INTERRUPT": 2*n + 1, f"ETHMAC{n}_LINK_SPEED": speed,
                f"ETHMAC{n}_RX_RING": 1})
            if events:
                self.constants.update({f"ETHMAC{n}_RX_HEADER": 16, f"ETHMAC{n}_EVENTS": 1})

    def words(self, **changes):
        entries = [(id, changes.pop(str(id), value)) for id, value in get_driver_entries(self.csr_regions, self.constants)]
        return [*b"NIC 2026-12-28", 0, *get_driver_table(entries)]

@needs_gcc
@pytest.mark.parametrize("image", [
    dict(), dict(macs=1, events=0, speed=1000), dict(macs=4, name="a"*30), dict(offset=0x800, speed=5000),
    dict(macs=1, ptm=True, name="ab"), dict(link=False),
], ids=str)
def test_driver_reads_the_table(parse, image):
    image = Image(**image)
    check_board(parse(image.words()), get_header(image), image.constants)

def test_entries_of_an_image_without_port():
    assert get_driver_entries({"ctrl": SoCCSRRegion(0x1000, 32, [CSRStorage(name="reset")])}, {}) is None

def test_build_refuses_what_the_driver_does_not_support():
    with pytest.raises(ValueError, match="Ethernet ports"):
        Image(macs=5).words()
    with pytest.raises(ValueError, match="24 bits"):
        get_driver_table([(MAC, 2**24)])
    with pytest.raises(ValueError, match="30 characters"):
        Image(name="a"*31).words()
    image = Image(ptm=True)
    image.csr_regions["ptm_requester"].obj[0] = CSRStorage(name="control", fields=[CSRField("trigger"), CSRField("enable")])
    with pytest.raises(ValueError, match="field enable"):
        image.words()
    image = Image()
    image.csr_regions["ethmac1"].obj[-1] = CSRStatus(name="link_status", fields=[CSRField("speed", size=16), CSRField("up")])
    with pytest.raises(ValueError, match="field up"):
        image.words()

def with_crc(words, start=15):
    crc = zlib.crc32(b"".join(word.to_bytes(4, "little") for word in words[start:-1]))
    return words[:-1] + [crc]

@needs_gcc
def test_driver_refuses_bad_tables(parse):
    good = Image().words()
    assert "error" not in parse(good)
    def error(words, **kwargs):
        return parse(words, **kwargs).get("error")
    # Gateware without table: older image, other project, name on the whole memory, board that left the bus.
    for words in [[*b"NIC 2026-12-28", 0], [], [0x41]*IDENTIFIER_WORDS, [NO_REG]*IDENTIFIER_WORDS,
        [0x41]*(IDENTIFIER_WORDS - 1) + [0], [0x41]*(IDENTIFIER_WORDS - 3) + [0, driver_table.MAGIC, 1 << 16]]:
        assert "no register table" in error(words)
    # Each word counts.
    for n in range(15, len(good)):
        assert error(good[:n] + [good[n] ^ 0x100] + good[n + 1:]), n
    assert "another version" in error(with_crc(good[:16] + [good[16] + 0x10000] + good[17:]))
    assert "too long"        in error(good[:16] + [1 << 16 | 0xffff] + good[17:])
    # Good CRC, bad values.
    for id, value in [(0x50, 0x20000), (0x5b, 0x1ff84), (0x51, 0x8002), (0x01, 0xfffffc)]:
        assert "bad entry" in error(Image().words(**{str(id): value})), hex(id)
    for id, value in [(0x41, 1024), (0x42, 0), (0x42, 33), (0x43, 33), (0x44, 32), (0x47, 8), (0x46, 0)]:
        assert "not supported" in error(Image().words(**{str(id): value})), hex(id)
    # Registers after the end of BAR0.
    assert "bad entry" in error(good, bar0_size=0x8000)
    # Entries: unknown ones are ignored, the required ones have to be there.
    entries = get_driver_entries(Image().csr_regions, Image().constants)
    assert "error" not in parse([0, *get_driver_table([(0x3f, 1), *entries, (0xff, 3)])])
    for n, (id, value) in enumerate(entries):
        words = [0, *get_driver_table(entries[:n] + entries[n + 1:])]
        if MAC_CSRS.get(id) in MAC_OPTIONAL_CSRS:
            assert not error(words), hex(id)
        elif id in [0x02, *MAC_CONSTANTS, *MAC_CSRS]:
            assert error(words), hex(id)
    assert "bad entry"         in error([0, *get_driver_table([(0x50, 0), *entries])])
    assert "too many Ethernet" in error([0, *get_driver_table([(MAC, n) for n in range(5)])])
    assert "not complete"      in error([0, *get_driver_table([])])
    assert "too long"          in error([0, *get_driver_table([(BOARD_NAME, 0x414141)]*11 + entries)])

# PCI IDs --------------------------------------------------------------------------------------------

def get_pci_ids(*files):
    """PCI IDs (vendor, device) of a driver's table."""
    source  = "".join(open(name).read() for name in files)
    defines = {name: int(value, 16) for name, value in re.findall(r"^#define (PCI\w+) +(0x\w+)", source, re.M)}
    ids     = [(defines[v], defines[d]) for v, d in re.findall(r"PCI_DEVICE\((\w+), +(\w+)\)", source)]
    assert ids
    return ids

def test_each_driver_has_its_own_boards():
    nic   = get_pci_ids(os.path.join(KERNEL, "main.c"))
    older = get_pci_ids(os.path.join(OLDER, "main.c"), os.path.join(OLDER, "config.h"))
    assert sorted(nic) == [(0x10ee, NIC_PCI_DEVICE_ID), (0x22c2, NIC_PCI_DEVICE_ID)]
    assert not set(nic) & set(older)
    assert (0x10ee, 0x7021) in older and (0x22c2, 0x1100) in older

# Driver build options -------------------------------------------------------------------------------

@needs_gcc
@pytest.mark.parametrize("options, boards, speeds", [
    ([],                                              {"sqrl_acorn": 1, "spec_a7": 1}, {1000: 1, 5000: 1, 10000: 1}),
    (['-DLITEX_NIC_BOARDS="sqrl_acorn"'],              {"sqrl_acorn": 1, "spec_a7": 0, "sqrl": 0}, {1000: 1}),
    (['-DLITEX_NIC_BOARDS="spec_a7","sqrl_acorn"'],    {"sqrl_acorn": 1, "spec_a7": 1, "": 0}, {}),
    (['-DLITEX_NIC_SPEEDS=5000,10000'],                {"spec_a7": 1}, {1000: 0, 5000: 1, 10000: 1}),
], ids=str)
def test_driver_options(tmp_path, options, boards, speeds):
    source    = read_kernel("main.c")
    lists     = source[source.index("#ifdef LITEX_NIC_BOARDS"):source.index("#define LITEETH_RX_LIGHT")]
    functions = source[source.index("/* Function to tell if this driver was built for a board"):
        source.index("/* Function to read and check the identifier")]
    checks    = "".join(f'\tif (litex_nic_board_enabled(&(struct litex_nic_board){{"{name}"}}) != {on}) return 1;\n'
        for name, on in boards.items())
    checks   += "".join(f"\tif (litex_nic_speed_enabled({speed}) != {on}) return 2;\n" for speed, on in speeds.items())
    (tmp_path / "options.c").write_text(f"""
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#define ARRAY_SIZE(a) (int)(sizeof(a)/sizeof((a)[0]))
struct litex_nic_board {{ char name[31]; }};
{lists}
{functions}
int main(void)
{{
{checks}	return 0;
}}
""")
    subprocess.run(["gcc", *options, "-o", "options", "options.c"], cwd=tmp_path, check=True)
    assert subprocess.run([tmp_path / "options"]).returncode == 0

def test_makefile_options(tmp_path):
    shutil.copy(os.path.join(KERNEL, "Makefile"), tmp_path)
    with open(tmp_path / "Makefile", "a") as f:
        f.write("\nshow:\n\t@printf '%s\\n' $(ccflags-y)\n")
    def flags(*options):
        return subprocess.run(["make", "-s", "show", *options], cwd=tmp_path, capture_output=True, text=True,
            check=True).stdout.split("\n")[1:-1]
    assert flags() == []
    assert flags("BOARDS= sqrl_acorn  spec_a7 ", "SPEEDS=5000 10000") == [
        '-DLITEX_NIC_BOARDS="sqrl_acorn","spec_a7"', "-DLITEX_NIC_SPEEDS=5000,10000"]

# SoCs -----------------------------------------------------------------------------------------------

def get_soc(target, kwargs):
    """Identifier memory, csr.h, constants and PCI ID of a target, built in another process (no toolchain)."""
    root   = os.path.join(os.path.dirname(__file__), "..")
    result = subprocess.run([sys.executable, "-c", f"""
import json
from litex.soc.integration.export import get_csr_header
import {target} as target
soc = target.BaseSoC(**{kwargs!r})
soc.finalize()
mem = soc.identifier.mem
print("SOC " + json.dumps([mem.width, mem.depth, mem.init, get_csr_header(soc.csr_regions, soc.constants,
    with_csr_base_define=False, with_access_functions=False), {{k: str(v) for k, v in soc.constants.items()}},
    soc.pcie_phy.config.get("Device_ID")]))
"""], cwd=root, env={**os.environ, "PYTHONPATH": os.pathsep.join([root, os.environ.get("PYTHONPATH", "")])},
        capture_output=True, text=True)
    assert result.returncode == 0, result.stderr[-3000:]
    return json.loads([line for line in result.stdout.split("\n") if line.startswith("SOC ")][-1][4:])

FIRMWARE = dict(white_rabbit_cpu_firmware="unused.bram")

@needs_gcc
@pytest.mark.parametrize("target, kwargs, speeds", [
    ("acorn_liteeth_nic", dict(),   [1000]*2),
    ("acorn_liteeth_nic", dict(with_events=False),    [1000]*2),
    ("acorn_liteeth_nic", dict(with_rx_header=False), [1000]*2),
    ("acorn_liteeth_nic", dict(sfp_phy="2500basex"),  [2500]*2),
    ("acorn_liteeth_nic", dict(sfp_phy="5gbaser"),    [5000]*2),
    ("acorn_liteeth_nic", dict(eth_ports="sfp1"),     [1000]),
    ("acorn_wr_nic",      FIRMWARE, [1000]),
], ids=str)
def test_targets(parse, target, kwargs, speeds):
    width, depth, words, header, constants, device_id = get_soc(target, kwargs)
    assert int(device_id, 16) == NIC_PCI_DEVICE_ID
    end = words.index(0)
    assert (width, depth) == (32, IDENTIFIER_WORDS)
    assert len(words) <= IDENTIFIER_WORDS
    assert bytes(words[:end]).decode() == constants["CONFIG_IDENTIFIER"]
    board = parse(words)
    check_board(board, header, constants)
    assert board["name"] == "sqrl_acorn"
    assert [mac["link_speed"] for mac in board["macs"]] == speeds
    # The White Rabbit images have a PTP clock.
    assert (board["ptm_requester_control"] != NO_REG) == (target == "acorn_wr_nic")

@pytest.mark.parametrize("target, kwargs", [
    ("spec_a7_liteeth_nic",      dict()),
    ("spec_a7_wr_nic",           FIRMWARE),
    ("hyvision_pcie_opt01_revf", FIRMWARE),
], ids=str)
def test_targets_of_the_litepcie_driver(target, kwargs):
    """Not tested with litex_nic: they keep the PCI ID of litepcie, without table."""
    width, depth, words, header, constants, device_id = get_soc(target, kwargs)
    ids = get_pci_ids(os.path.join(OLDER, "main.c"), os.path.join(OLDER, "config.h"))
    assert device_id is None or (0x10ee, int(device_id, 16)) in ids
    assert bytes(words) == constants["CONFIG_IDENTIFIER"].encode() + b"\0"
    assert not any("LINK_SPEED" in name for name in constants)

def test_unknown_driver():
    from litex_boards.platforms import sqrl_acorn
    from litex_wr_nic.gateware.soc import LiteXWRNICSoC
    soc = LiteXWRNICSoC(sqrl_acorn.Platform(variant="cle-215+"), 100e6, ident="NIC", ident_version=True)
    with pytest.raises(ValueError, match="driver"):
        soc.add_pcie_nic(driver="other")
    with pytest.raises(ValueError, match="litex_nic"):
        soc.add_pcie_nic(with_events=True)
