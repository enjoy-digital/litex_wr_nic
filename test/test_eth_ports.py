#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Ethernet port options (--eth-ports, --sfp-phy), with the Acorn LiteEth NIC target built
(no toolchain run)."""

import argparse
import json
import subprocess
import sys
from pathlib import Path

import pytest

from litex_wr_nic.eth_ports import (SFP_PHYS, parse_eth_ports, check_sfp_phy, sfp_index,
    add_eth_port_arguments)

ROOT = Path(__file__).resolve().parents[1]


def _run_fresh(target, code):
    """Build a target in a fresh interpreter, return the JSON its code prints last.

    litex_wr_nic.gateware.soc replaces LiteEth's MAC SRAM with its own when it is imported, before any
    LiteEth MAC module: other test modules import them."""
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
    check_sfp_phy("2500basex", ["1000basex", "2500basex"])
    with pytest.raises(ValueError, match="not supported on the X"):
        check_sfp_phy("2500basex", ["1000basex"], board="the X")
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

# Acorn LiteEth NIC --------------------------------------------------------------------------------

@pytest.mark.parametrize("kwargs,ports,phys", [
    (dict(),                                        ["sfp0", "sfp1"], ["A7_1000BASEX"]*2),
    (dict(sfp_phy="2500basex"),                     ["sfp0", "sfp1"], ["A7_2500BASEX32"]*2),
    (dict(eth_ports="sfp1"),                        ["sfp1"],         ["A7_1000BASEX"]),
])
def test_acorn_liteeth_nic_ports(kwargs, ports, phys):
    r = _run_fresh("acorn_liteeth_nic.py", f"""
with contextlib.redirect_stdout(io.StringIO()):
    soc = target.BaseSoC(**{kwargs!r})
print(json.dumps(dict(
    ports    = [f.name for f in soc.eth_link_status.fields.fields],
    phys     = [type(p).__name__ for p in soc.ethphys],
    loc      = soc.platform.toolchain.pre_placement_commands[-1],
    tx_clk   = [p.cd_eth_tx.clk is soc.ethphys[0].cd_eth_tx.clk for p in soc.ethphys],
)))
""")
    assert r["ports"] == ports and r["phys"] == phys
    assert "GTPE2_CHANNEL_X0Y7" in r["loc"]
    # 2500BASE-X: the SFP PHYs after the first take its TX clocks.
    if kwargs.get("sfp_phy") == "2500basex":
        assert all(r["tx_clk"])
    elif len(ports) > 1:
        assert r["tx_clk"] == [True, False]


@pytest.mark.parametrize("kwargs,match", [
    (dict(eth_ports="rj45"),                            "rj45 is not an Ethernet port of LiteX Acorn Baseboard Mini"),
    (dict(sfp_phy="10gbaser"),                          "unknown line standard"),
    (dict(eth_rx_slots=64),                             "64 not supported (1 to 32"),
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
