#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""5GBASE-R on the Acorn (acorn_liteeth_nic.py --sfp-phy 5gbaser): generated Verilog, XDC and CSRs
(no toolchain run). QPLL dividers, ownership of the shared QPLL reset, TX clock sharing between the
SFP ports and the transceiver clock constraints."""

import csv
import re
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]

# Helpers ------------------------------------------------------------------------------------------

class _Build:
    def __init__(self, path):
        gateware   = path / "gateware"
        self.v     = (gateware / "sqrl_acorn.v").read_text()
        self.xdc   = (gateware / "sqrl_acorn.xdc").read_text()
        self.csr   = list(csv.reader((path / "csr.csv").read_text().splitlines()))
        # Continuous assignments: {net: expression}.
        self.assigns = dict(re.findall(r"^assign (\S+) = (.*);$", self.v, re.M))

    def instances(self, kind):
        """Port connections ({port: net}) of the instances of a primitive, in Verilog order."""
        pattern = r"^" + kind + r"\s(?:#\(.*?^\)\s)?\w+\s*\((.*?)^\);"
        blocks  = re.findall(pattern, self.v, re.M | re.S)
        return [dict(re.findall(r"\.(\w+)\s*\(([^()]*)\)", b)) for b in blocks]

    def source(self, net):
        """Follow plain net-to-net assignments back to the driving net."""
        while net in self.assigns and re.fullmatch(r"\w+", self.assigns[net]):
            net = self.assigns[net]
        return net

    def drivers(self, net):
        """Lines assigning the net (continuous or procedural)."""
        return re.findall(r"^\s*(?:assign\s+)?" + net + r"\s*<?=.*$", self.v, re.M)

    def sync_targets(self, clk):
        """Registers assigned in the always blocks clocked by clk."""
        blocks = re.findall(r"^always @\(posedge " + clk + r"\) begin$(.*?)^end$", self.v, re.M | re.S)
        return {r for b in blocks for r in re.findall(r"^\s*(\w+)\s*<=", b, re.M)}

    def create_clocks(self):
        """{name: (period, net)} of the create_clock constraints, asserting unique names."""
        pattern = r"^create_clock -name (\S+) -period (\S+) \[get_\w+ (\S+)\]"
        clocks  = re.findall(pattern, self.xdc, re.M)
        names  = [name for name, _, _ in clocks]
        assert len(names) == len(set(names)), names
        return {name: (float(period), net) for name, period, net in clocks}

    def csr_registers(self):
        return [row[1] for row in self.csr if row[0] == "csr_register"]

    def identifier(self):
        return [row[2] for row in self.csr if row[:2] == ["constant", "config_identifier"]][0]


def _build(tmp_path_factory, eth_ports):
    path = tmp_path_factory.mktemp("acorn_5gbaser")
    r = subprocess.run([sys.executable, str(ROOT / "acorn_liteeth_nic.py"),
        "--sfp-phy",        "5gbaser",
        "--eth-ports",      eth_ports,
        "--pcie-device-id", "E021",
        "--output-dir",     str(path),
        "--skip-software-headers",
    ], cwd=ROOT, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr[-2000:]
    return _Build(path)


@pytest.fixture(scope="module")
def two_ports(tmp_path_factory):
    return _build(tmp_path_factory, "sfp0,sfp1")


@pytest.fixture(scope="module")
def sfp1_only(tmp_path_factory):
    return _build(tmp_path_factory, "sfp1")

# QPLL ---------------------------------------------------------------------------------------------

def test_qpll_dividers(two_ports):
    # PLL0: PCIe (100 MHz x 5 x 5). PLL1: Ethernet, 171.875 MHz x 3 x 5 = 2.578125 GHz.
    v = two_ports.v
    assert re.search(r"\.PLL0_FBDIV\s*\(3'd5\)", v) and re.search(r"\.PLL0_FBDIV_45\s*\(3'd5\)", v)
    assert re.search(r"\.PLL1_FBDIV\s*\(\d+'d3\)", v)
    assert re.search(r"\.PLL1_FBDIV_45\s*\(3'd5\)", v)
    assert re.search(r"\.PLL1REFCLKSEL\s*\(3'd7\)", v) # GTGREFCLK1 (fabric PLL).


@pytest.mark.parametrize("build", ["two_ports", "sfp1_only"])
def test_first_phy_owns_the_qpll_reset(build, request):
    b = request.getfixturevalue(build)
    common = b.instances("GTPE2_COMMON")
    assert len(common) == 1
    reset = common[0]["PLL1RESET"]
    drivers = b.drivers(reset)
    assert len(drivers) == 1, drivers
    assert "gtptxinit_qpll_reset" in b.source(reset)
    if build == "two_ports":
        assert "ethphy0" in b.source(reset)

# Clocking -----------------------------------------------------------------------------------------

def test_second_phy_takes_the_first_phys_tx_clocks(two_ports):
    b = two_ports
    gtp0, gtp1 = b.instances("GTPE2_CHANNEL")
    mmcms = b.instances("MMCME2_ADV")
    eth_mmcms = [m for m in mmcms if "ethphy" in m["CLKIN1"]]
    # PCIe MMCM + 3 Ethernet MMCMs: SFP0 TX (shared), SFP0 RX, SFP1 RX.
    assert len(mmcms) == 4 and len(eth_mmcms) == 3
    assert sum("ethphy0" in m["CLKIN1"] for m in eth_mmcms) == 2
    tx_mmcm = [m for m in eth_mmcms if b.source(gtp0["TXUSERRDY"]) == m["LOCKED"]]
    assert len(tx_mmcm) == 1
    # Same TXUSRCLK/TXUSRCLK2 nets on both GTPs, from the SFP0 TX MMCM's clock buffers.
    for port in ["TXUSRCLK", "TXUSRCLK2"]:
        assert gtp0[port] == gtp1[port]
        src = b.source(gtp1[port])
        assert "ethphy0" in src and "clkout_buf" in src
        bufg = [i for i in b.instances("BUFG") if i["O"] == src]
        assert len(bufg) == 1 and bufg[0]["I"] in tx_mmcm[0].values()
    # SFP1's TXUSERRDY follows the shared TX MMCM's lock; its RX clocks stay its own.
    assert b.source(gtp1["TXUSERRDY"]) == tx_mmcm[0]["LOCKED"]
    assert gtp1["RXUSRCLK2"] != gtp0["RXUSRCLK2"] and "ethphy1" in gtp1["RXUSRCLK2"]
    # SFP1's TXOUTCLK is left unused (no BUFG).
    assert not [i for i in b.instances("BUFG") if i["I"] == gtp1["TXOUTCLK"]]


def test_second_phy_tx_reset_follows_the_shared_tx_mmcm(two_ports):
    # SFP1's eth_tx domain (shared clock) is reset by its own synchronizer on the SFP0 TX MMCM lock.
    b = two_ports
    gtp0, gtp1 = b.instances("GTPE2_CHANNEL")
    sync = [f for f in b.instances("FDPE") if f["Q"] == "ethphy1_eth_tx_rst"]
    assert len(sync) == 1
    assert b.source(sync[0]["C"]) == b.source(gtp1["TXUSRCLK2"])
    pre = b.assigns[sync[0]["PRE"]]
    assert re.fullmatch(r"\(~(\w+)\)", pre)
    assert b.source(pre[2:-1]) == b.source(gtp0["TXUSERRDY"])

# Resets -------------------------------------------------------------------------------------------

def test_second_phy_reset_follows_the_first(two_ports):
    # The SFP0 PHY reset (shared QPLL/TX MMCM) also resets SFP1; the SFP1 PHY reset only SFP1.
    b = two_ports
    storages = set(re.findall(r"^assign builder_csr_bankarray_csrbank\d+_reset_w = (\w*ethphy\w+);$",
        b.v, re.M))
    assert len(storages) == 2
    def reset_sources(n):
        net  = [net for net in b.assigns if net.startswith(f"main_ethphy{n}") and
            net.endswith("_tx_init_reset")]
        assert len(net) == 1
        expr = b.assigns.get(b.source(net[0]), b.source(net[0]))
        return {b.source(operand) for operand in re.findall(r"\w+", expr)}
    ethphy0_reset = reset_sources(0)
    assert len(ethphy0_reset) == 1 and ethphy0_reset < storages
    assert reset_sources(1) == storages

# MAC ----------------------------------------------------------------------------------------------

def test_mac_datapath_in_sys(two_ports):
    # Preamble/CRC/padding stages in sys (mac_sys_datapath): only CDCs/packet FIFOs at 161 MHz.
    b = two_ports
    stage = re.compile(r"crc|preamble|padding")
    assert [r for r in b.sync_targets("sys_clk") if stage.search(r)]
    for clk in ["ethphy0_eth_rx_clk", "ethphy1_eth_rx_clk", "ethphy1_eth_tx_clk"]:
        regs = b.sync_targets(clk)
        assert regs and not [r for r in regs if stage.search(r)]


def test_transceiver_clock_constraints(two_ports, sfp1_only):
    for b, nclocks in [(two_ports, 3), (sfp1_only, 2)]:
        gtps   = b.instances("GTPE2_CHANNEL")
        clocks = {net: period for period, net in b.create_clocks().values()}
        # One create_clock at linerate/16 (3.103 ns) per used TXOUTCLK/RXOUTCLK, no duplicate.
        used = [gtps[0]["TXOUTCLK"]] + [gtp["RXOUTCLK"] for gtp in gtps]
        assert len(used) == nclocks
        assert {net for net, period in clocks.items() if period == 3.103} == set(used)
        assert len(re.findall(r"create_clock .*-period 3\.103", b.xdc)) == nclocks

# CSRs/Identifier ----------------------------------------------------------------------------------

def test_csrs_and_identifier(two_ports, sfp1_only):
    for b, nports in [(two_ports, 2), (sfp1_only, 1)]:
        regs = b.csr_registers()
        assert len(regs) == len(set(regs))
        for n in range(nports):
            for name in ["reset", "control", "status", "rx_prbs_errors"]:
                assert f"ethphy{n}_{name}" in regs
        assert f"ethphy{nports}_status" not in regs
        assert "main_eth_link_status" in regs and "main_eth_phy_status" in regs
    assert "(SFP0+SFP1 5GBASE-R)" in two_ports.identifier()
    assert "(SFP1 5GBASE-R)" in sfp1_only.identifier()
