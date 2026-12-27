#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Ethernet port options (--eth-ports, --sfp-phy) and the Acorn baseboards (--baseboard), with the
LiteEth NIC targets built (no toolchain run)."""

import argparse
import json
import subprocess
import sys
from pathlib import Path

import pytest

from litex_wr_nic.eth_ports import (SFP_PHYS, parse_eth_ports, check_sfp_phy, sfp_index,
    add_eth_port_arguments)
from litex_wr_nic.acorn_baseboard import (ACORN_BASEBOARDS, acorn_platform,
    pcie_gtp_loc_commands)

ROOT = Path(__file__).resolve().parents[1]


def _run_fresh(target, code):
    """Build a target in a fresh interpreter (see test_tang_liteeth_nic._run_fresh), return the JSON
    its code prints last."""
    script = f"""
import importlib.util, io, contextlib, json
spec   = importlib.util.spec_from_file_location("t", {str(ROOT / target)!r})
target = importlib.util.module_from_spec(spec)
spec.loader.exec_module(target)
{code}
"""
    r = subprocess.run([sys.executable, "-c", script], cwd=ROOT, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr[-2000:]
    return json.loads(r.stdout.strip().splitlines()[-1])

# Helpers ------------------------------------------------------------------------------------------

def test_parse_eth_ports():
    assert parse_eth_ports("sfp0, SFP1,rj45", ["sfp0", "sfp1", "rj45"]) == ["sfp0", "sfp1", "rj45"]
    assert parse_eth_ports(["sfp1"], ["sfp0", "sfp1"]) == ["sfp1"]
    with pytest.raises(ValueError, match="rj45 is not an Ethernet port of the X"):
        parse_eth_ports("rj45", ["sfp0"], board="the X")
    with pytest.raises(ValueError, match="twice"):
        parse_eth_ports("sfp0,sfp0", ["sfp0"])
    with pytest.raises(ValueError, match="no Ethernet port"):
        parse_eth_ports("", ["sfp0"])
    assert [sfp_index(p) for p in ("sfp0", "sfp1", "rj45")] == [0, 1, None]


def test_sfp_phys_and_line_rates():
    # Line rates the PHYs and transceiver PLLs are set from.
    assert SFP_PHYS["1000basex"][0] == 1.25e9 and SFP_PHYS["2500basex"][0] == 3.125e9
    assert SFP_PHYS["5gbaser"][0] == 5.15625e9 and SFP_PHYS["10gbaser"][0] == 10.3125e9
    check_sfp_phy("2500basex", ["1000basex", "2500basex"])
    with pytest.raises(ValueError, match="not supported on the X"):
        check_sfp_phy("10gbaser", ["1000basex"], board="the X")
    with pytest.raises(ValueError, match="unknown line standard"):
        check_sfp_phy("2500base-x", ["1000basex"])


def test_eth_port_arguments():
    parser = argparse.ArgumentParser()
    add_eth_port_arguments(parser, "sfp0, sfp1", "sfp0", ["1000basex", "2500basex"])
    args = parser.parse_args([])
    assert (args.eth_ports, args.sfp_phy) == ("sfp0", "1000basex")
    args = parser.parse_args(["--eth-ports", "sfp0,sfp1", "--sfp-phy", "2500basex"])
    assert (args.eth_ports, args.sfp_phy) == ("sfp0,sfp1", "2500basex")
    with pytest.raises(SystemExit):
        parser.parse_args(["--sfp-phy", "10gbaser"])

# Acorn Baseboards ---------------------------------------------------------------------------------

def _io_pins(baseboard):
    """{(name, number, subsignal): pin} of a baseboard's Acorn-side IOs."""
    pins = {}
    for name, number, *items in ACORN_BASEBOARDS[baseboard]["io"]:
        for item in items:
            if type(item).__name__ == "Subsignal":
                pins[(name, number, item.name)] = " ".join(c.identifiers[0] for c in item.constraints
                    if type(c).__name__ == "Pins")
    return pins


def test_acorn_baseboards_swap_the_sfp_and_pcie_lanes():
    # Mini: SFP0 on X0Y5 (D5/D11), PCIe on X0Y7 (D7/D9). Standard: PCIe on X0Y5, SFP on X0Y7.
    mini, std = _io_pins("mini"), _io_pins("standard")
    assert (mini[("sfp", 0, "txp")], mini[("sfp", 0, "rxp")]) == ("D5", "D11")
    assert (mini[("pcie_x1", 0, "tx_p")], mini[("pcie_x1", 0, "rx_p")]) == ("D7", "D9")
    assert (std[("sfp", 0, "txp")], std[("sfp", 0, "rxp")]) == ("D7", "D9")
    assert (std[("pcie_x1", 0, "tx_p")], std[("pcie_x1", 0, "rx_p")]) == ("D5", "D11")
    # Same M.2 refclk, PERST#, SMBus and UART pins on both.
    for key in [("pcie_x1", 0, "clk_p"), ("pcie_x1", 0, "rst_n"), ("sfp_i2c", 0, "sda"),
        ("sfp_i2c", 0, "scl"), ("serial", 0, "tx"), ("serial", 0, "rx")]:
        assert mini[key] == std[key], key
    assert ("sfp", 1, "txp") not in std
    assert "GTPE2_CHANNEL_X0Y7" in pcie_gtp_loc_commands("mini")[1]
    assert "GTPE2_CHANNEL_X0Y5" in pcie_gtp_loc_commands("standard")[1]
    assert ACORN_BASEBOARDS["mini"]["tested"] and not ACORN_BASEBOARDS["standard"]["tested"]


def test_acorn_platforms_request_the_baseboard_pins():
    for baseboard, nsfps in [("mini", 2), ("standard", 1)]:
        platform = acorn_platform(baseboard)
        for n in range(nsfps):
            platform.request("sfp", n)
        with pytest.raises(Exception):
            platform.request("sfp", nsfps)


@pytest.mark.parametrize("kwargs,ports,loc,polarity_csr,phys", [
    (dict(),                                              ["sfp0", "sfp1"], "X0Y7", False, ["A7_1000BASEX"]*2),
    (dict(sfp_phy="2500basex"),                           ["sfp0", "sfp1"], "X0Y7", False, ["A7_2500BASEX32"]*2),
    (dict(eth_ports="sfp1"),                              ["sfp1"],         "X0Y7", False, ["A7_1000BASEX"]),
    (dict(baseboard="standard"),                          ["sfp0"],         "X0Y5", True,  ["A7_1000BASEX"]),
    (dict(baseboard="standard", sfp_phy="2500basex"),     ["sfp0"],         "X0Y5", True,  ["A7_2500BASEX32"]),
    (dict(sfp_phy="5gbaser"),                             ["sfp0", "sfp1"], "X0Y7", True,  ["A7_5GBASER"]*2),
    (dict(sfp_phy="5gbaser", eth_ports="sfp1"),           ["sfp1"],         "X0Y7", True,  ["A7_5GBASER"]),
    (dict(baseboard="standard", sfp_phy="5gbaser"),       ["sfp0"],         "X0Y5", True,  ["A7_5GBASER"]),
])
def test_acorn_liteeth_nic_ports(kwargs, ports, loc, polarity_csr, phys):
    r = _run_fresh("acorn_liteeth_nic.py", f"""
with contextlib.redirect_stdout(io.StringIO()):
    soc = target.BaseSoC(**{kwargs!r})
def pol_csr(p):
    # BASE-X: GTP RXPOLARITY parameter. 5GBASE-R: PMA polarity signal, driven by the CSR.
    if hasattr(p, "gtp_params"):
        return not isinstance(p.gtp_params["i_RXPOLARITY"], int)
    csr = getattr(soc, "sfp_polarity", None)
    return csr is not None and any(getattr(s, "l", None) is p.pma.rx_polarity and
        getattr(s, "r", None) is csr.fields.rx for s in soc._fragment.comb)
print(json.dumps(dict(
    ports    = [f.name for f in soc.eth_link_status.fields.fields],
    phys     = [type(p).__name__ for p in soc.ethphys],
    loc      = soc.platform.toolchain.pre_placement_commands[-1],
    polarity = hasattr(soc, "sfp_polarity"),
    pol_csr  = [pol_csr(p) for p in soc.ethphys],
    tx_clk   = [p.cd_eth_tx.clk is soc.ethphys[0].cd_eth_tx.clk for p in soc.ethphys],
)))
""")
    assert r["ports"] == ports and r["phys"] == phys
    assert f"GTPE2_CHANNEL_{loc}" in r["loc"]
    assert r["polarity"] == polarity_csr
    # Standard (and 5GBASE-R): the polarity CSR drives the GTP's RXPOLARITY (else a constant).
    assert r["pol_csr"] == [polarity_csr]*len(ports)
    # 2500BASE-X/5GBASE-R: the SFP PHYs after the first take its TX clocks.
    if kwargs.get("sfp_phy") in ["2500basex", "5gbaser"]:
        assert all(r["tx_clk"])
    elif len(ports) > 1:
        assert r["tx_clk"] == [True, False]


@pytest.mark.parametrize("kwargs,match", [
    (dict(baseboard="standard", eth_ports="sfp0,rj45"), "wired to the baseboard's ECP5"),
    (dict(eth_ports="rj45"),                            "rj45 is not an Ethernet port of LiteX Acorn Baseboard Mini"),
    (dict(baseboard="standard", eth_ports="sfp1"),      "sfp1 is not an Ethernet port of LiteX Acorn Baseboard"),
    (dict(sfp_phy="10gbaser"),                          "not supported on the Acorn"),
    (dict(eth_rx_slots=64),                             "64 not supported (1 to 32"),
    (dict(baseboard="max"),                             "unknown Acorn baseboard"),
])
def test_acorn_liteeth_nic_rejects(kwargs, match):
    r = _run_fresh("acorn_liteeth_nic.py", f"""
try:
    with contextlib.redirect_stdout(io.StringIO()):
        target.BaseSoC(**{kwargs!r})
    print(json.dumps(None))
except ValueError as e:
    print(json.dumps(str(e)))
""")
    assert r is not None and match in r


def test_acorn_wr_nic_checks_the_baseboard_sfp():
    r = _run_fresh("acorn_wr_nic.py", """
try:
    target.BaseSoC(baseboard="standard", white_rabbit_sfp_connector=1)
    print(json.dumps(None))
except ValueError as e:
    print(json.dumps(str(e)))
""")
    assert r is not None and "has no SFP1" in r

# SPEC-A7 ------------------------------------------------------------------------------------------

def test_spec_a7_liteeth_nic_ports():
    r = _run_fresh("spec_a7_liteeth_nic.py", """
for ports in ("sfp0", "sfp1"):
    with contextlib.redirect_stdout(io.StringIO()):
        target.BaseSoC(eth_ports=ports)
errors = []
for kwargs in (dict(eth_ports="sfp0,sfp1"), dict(sfp_phy="2500basex"), dict(eth_ports="rj45"),
    dict(sfp_phy="5gbaser")):
    try:
        target.BaseSoC(**kwargs)
    except ValueError as e:
        errors.append(str(e))
print(json.dumps(dict(errors=errors)))
""")
    assert len(r["errors"]) == 4
    assert "one SFP port at a time" in r["errors"][0]
    assert "not supported on the SPEC-A7" in r["errors"][1]
    assert "rj45 is not an Ethernet port of the SPEC-A7" in r["errors"][2]
    assert "5gbaser is not supported on the SPEC-A7" in r["errors"][3]
