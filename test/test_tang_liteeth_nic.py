#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Construction of tang_mega_138k_pro_liteeth_nic.py in each mode (no toolchain run)."""

import importlib.util
import json
import re
import subprocess
import sys
from pathlib import Path

import pytest

from litex_wr_nic.gateware.fpga_reload import FPGAReload

ROOT = Path(__file__).resolve().parents[1]

spec   = importlib.util.spec_from_file_location("tang_liteeth_nic", ROOT / "tang_mega_138k_pro_liteeth_nic.py")
target = importlib.util.module_from_spec(spec)
spec.loader.exec_module(target)


def _run_fresh(code):
    """Run code in a fresh interpreter (see test_eth_ports._run_fresh)."""
    script = f"""
import importlib.util, json
spec   = importlib.util.spec_from_file_location("t", {str(ROOT / "tang_mega_138k_pro_liteeth_nic.py")!r})
target = importlib.util.module_from_spec(spec)
spec.loader.exec_module(target)
{code}
"""
    r = subprocess.run([sys.executable, "-c", script], cwd=ROOT, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr[-2000:]
    return json.loads(r.stdout.strip().splitlines()[-1])


def test_customized_phy_top_wires_the_lane_ports_to_the_quad_pins():
    from litex_wr_nic.gateware.gw5_pcie_serdes import customized_phy_top
    wrapper = """
wire [87:0] Customized_PHY_Top_q1_ln1_rx_data_o;
wire [79:0] q1_fabric_ln1_txdata_i;
Customized_PHY_Top Customized_PHY_Top_inst (
    .q1_ln1_rx_data_o(Customized_PHY_Top_q1_ln1_rx_data_o[87:0]),
    .q1_ln1_signal_detect_o(x),
    .Q1_FABRIC_LN1_TXDATA_I(q1_fabric_ln1_txdata_i),
    .Q1_LANE1_CHBOND_START(y),
    .q1_ln1_tx_data_i(Customized_PHY_Top_q1_ln1_tx_data_i[79:0]),
    .Q1_FABRIC_LN1_RXDATA_O(q1_fabric_ln1_rxdata_o[87:0])
);"""
    v = customized_phy_top(wrapper)
    assert "output [87:0] q1_ln1_rx_data_o;" in v and "input [87:0] Q1_FABRIC_LN1_RXDATA_O;" in v
    assert "assign q1_ln1_rx_data_o = Q1_FABRIC_LN1_RXDATA_O;" in v
    assert "assign Q1_FABRIC_LN1_TXDATA_I = q1_ln1_tx_data_i;" in v
    assert "assign Q1_LANE1_CHBOND_START = 1'd0;" in v
    assert "assign q1_ln1_signal_detect_o = 1'd0;" in v


def test_pcie_nic_on_the_rj45_port():
    r = _run_fresh("""
soc = target.BaseSoC(eth_ports="rj45", with_pcie=True)
print(json.dumps(dict(
    nlanes     = soc.pcie_phy.nlanes,
    data_width = soc.pcie_phy.data_width,
    modules    = [n for n in ("ethmac0", "pcie_dma0", "pcie_dma1", "ptm_requester") if hasattr(soc, n)],
    ethmac0    = soc.mem_map["ethmac0"],
    sys_clk    = soc.sys_clk_freq,
)))
""")
    # Gowin x4 hard controller, 64-bit core datapath, one DMA per Ethernet port, and no PTM
    # requester (the Gowin IP has no PTM).
    assert (r["nlanes"], r["data_width"]) == (4, 64)
    assert r["modules"] == ["ethmac0", "pcie_dma0"]
    # The MAC buffers sit where the NIC driver expects them (BAR0).
    assert r["ethmac0"] == 0x0002_0000
    assert r["sys_clk"] == 75e6


def test_pcie_serdes_csr_and_clock_constraints(tmp_path):
    csr = tmp_path / "pcie_x4.csr"
    csr.write_text("upar_write_driver(0xb00000,0x00FFAA55)\n")
    r = _run_fresh(f"""
soc = target.BaseSoC(eth_ports="rj45", with_pcie=True, pcie_serdes_csr={str(csr)!r})
toolchain = soc.platform.toolchain
print(json.dumps(dict(
    tcl     = toolchain.additional_tcl_commands,
    retime  = toolchain.options.get("serdesRetiming"),
    clocks  = {{str(name): pin for _, _, _, _, name, pin in toolchain.generated_clocks}},
)))
""")
    assert "set_csr gw5_pcie.csr" in r["tcl"]
    assert any("0xb000c8,0xE02122C2" in command for command in r["tcl"]) # PCI ID of the NIC.
    assert r["retime"] == 1
    # The PLL outputs are declared on its pins, the PCIe clock under LitePCIe's false-path name.
    assert r["clocks"]["pcie_clk"] == "PLL/CLKOUT1" and "PLL/CLKOUT0" in r["clocks"].values()


def test_sfp_and_pcie_need_the_pcie_serdes_configuration():
    with pytest.raises(ValueError, match="pcie-serdes-csr"):
        target.BaseSoC(eth_ports="sfp0", with_pcie=True)


def test_nic_pcie_id():
    csr = "upar_write_driver(0xb000c8,0x110022C2)\nupar_write_driver(0xb000cc,0x02000000)\n"
    assert target.set_nic_pcie_id(csr) == csr.replace("0x110022C2", "0xE02122C2")
    # The configuration can also leave the ID of Gowin's IP.
    assert target.set_nic_pcie_id("upar_write_driver(0xb000cc,0x02000000)\r\n") == (
        "upar_write_driver(0xb000cc,0x02000000)\nupar_write_driver(0xb000c8,0xE02122C2)\n")
    with pytest.raises(ValueError, match="No register writes"): # Not a SerDes configuration.
        target.set_nic_pcie_id("not a configuration\n")


def test_combined_serdes_configuration_keeps_the_lane_q1_and_the_pcie_q0_writes():
    pcie = ("upar_write_driver(0xb00000,0x00FFAA55)\r\n"
            "upar_write_driver(0x808760,0x0041C010)\r\n" # Q0 reference mux, PCIe value.
            "upar_write_driver(0x90882c,0x01000300)\r\n" # Q1 default from the PCIe template.
            "upar_write_driver(0xb000cc,0x02000000)\r\n")
    lane = ("# lane\n"
            "upar_write_driver(0xb00000,0x00FFAA55) # top.checkRegAcess\n"
            "upar_write_driver(0x808760,0x0001D010) # q0.cfg_refclk_mux\n"
            "upar_write_driver(0x908760,0x00015410) # q1.cfg_refclk_mux\n"
            "upar_write_driver(0xc10008,0x00000003) # q1.cfg_quad_cmn\n"
            "upar_write_driver(0x90882c,0x00707320) # q1.preload_spec_phy\n")
    writes = [l for l in target.combine_serdes_csr(pcie, lane).splitlines() if not l.startswith("#")]
    assert writes == [
        # Lane first, whole.
        "upar_write_driver(0xb00000,0x00FFAA55)",
        "upar_write_driver(0x808760,0x0001D010)",
        "upar_write_driver(0x908760,0x00015410)",
        "upar_write_driver(0xc10008,0x00000003)",
        "upar_write_driver(0x90882c,0x00707320)",
        # Then PCIe without its Q1 writes: Q0 ends with the PCIe reference mux.
        "upar_write_driver(0xb00000,0x00FFAA55)",
        "upar_write_driver(0x808760,0x0041C010)",
        "upar_write_driver(0xb000cc,0x02000000)",
    ]


@pytest.mark.parametrize("sfp", [0, 1])
def test_pcie_nic_on_an_sfp_port(tmp_path, sfp):
    csr = tmp_path / "pcie_x4.csr"
    csr.write_text("upar_write_driver(0x808760,0x0041C010)\n")
    r = _run_fresh(f"""
soc = target.BaseSoC(eth_ports="sfp{sfp}", with_pcie=True, pcie_serdes_csr={str(csr)!r})
print(json.dumps(dict(
    tcl     = soc.platform.toolchain.additional_tcl_commands,
    modules = [n for n in ("ethmac0", "pcie_dma0", "link_up_events", "tx_clk_freq") if hasattr(soc, n)],
    q1      = soc.pcie_phy.q1_lanes,
    params  = sorted(k for k in soc.pcie_phy.ip_params if "Customized_PHY_Top" in k),
    quads   = sum(1 for s in soc.ethphy.serdes._fragment.specials if getattr(s, "of", None) == "GTR12_QUAD"),
)))
""")
    tcl = r["tcl"]
    # One configuration, the combined one: the lane's writes first, then the PCIe Q0 writes.
    assert [c for c in tcl if c.startswith("set_csr")] == ["set_csr gw5_pcie_1000basex.csr"]
    content = next(c for c in tcl if c.startswith("puts -nonewline $serdes_csr"))
    assert content.index("0x908760,0x00015410") < content.index("0x808760,0x0041C010")
    assert r["modules"] == ["ethmac0", "pcie_dma0", "link_up_events", "tx_clk_freq"]
    # The SFP lane drives the PCIe SerDes wrapper's Q1 lane, without a quad of its own.
    assert r["q1"] == [sfp] and r["quads"] == 0
    assert f"i_Customized_PHY_Top_q1_ln{sfp}_tx_data_i" in r["params"]
    assert f"o_Customized_PHY_Top_q1_ln{sfp}_rx_data_o" in r["params"]


def test_pcie_nic_on_both_sfp_ports(tmp_path):
    csr = tmp_path / "pcie_x4.csr"
    csr.write_text("upar_write_driver(0x808760,0x0041C010)\nupar_write_driver(0x9003a6,0x00410000)\n")
    r = _run_fresh(f"""
soc = target.BaseSoC(eth_ports="sfp0,sfp1", with_pcie=True, pcie_serdes_csr={str(csr)!r})
names = ("ethphy0", "ethphy1", "ethmac0", "ethmac1", "pcie_dma0", "pcie_dma1",
    "sfp0_link_up_events", "sfp1_link_down_events", "sfp0_tx_clk_freq", "sfp1_rx_clk_freq")
print(json.dumps(dict(
    tcl     = soc.platform.toolchain.additional_tcl_commands,
    modules = [n for n in names if hasattr(soc, n)],
    q1      = soc.pcie_phy.q1_lanes,
    params  = sorted(k for k in soc.pcie_phy.ip_params if "Customized_PHY_Top" in k),
    quads   = sum(1 for p in soc.ethphys for s in p.serdes._fragment.specials if getattr(s, "of", None) == "GTR12_QUAD"),
    csr_aw  = soc.csr.address_width,
)))
""")
    tcl = r["tcl"]
    assert [c for c in tcl if c.startswith("set_csr")] == ["set_csr gw5_pcie_1000basex.csr"]
    content = next(c for c in tcl if c.startswith("puts -nonewline $serdes_csr"))
    # The two-lane configuration (both lanes' PCS), then PCIe Q0 without its Q1 writes.
    assert "0x909068,0x000001FB" in content and "0x909268,0x000001FB" in content
    assert content.index("0x909268") < content.index("0x808760,0x0041C010")
    assert "0x9003a6" not in content
    assert r["modules"] == list(("ethphy0", "ethphy1", "ethmac0", "ethmac1", "pcie_dma0", "pcie_dma1",
        "sfp0_link_up_events", "sfp1_link_down_events", "sfp0_tx_clk_freq", "sfp1_rx_clk_freq"))
    assert r["q1"] == [0, 1] and r["quads"] == 0
    for lane in (0, 1):
        assert f"i_Customized_PHY_Top_q1_ln{lane}_tx_data_i" in r["params"]
    assert r["csr_aw"] == 15


@pytest.mark.parametrize("sfp", [[0, 1], 1])
def test_pcie_nic_on_the_sfp_ports_and_the_rj45_port(tmp_path, sfp):
    """rj45 after SFP ports in --eth-ports: the RJ45 port as the last NIC interface."""
    eth_ports = ",".join(f"sfp{n}" for n in (sfp if isinstance(sfp, list) else [sfp])) + ",rj45"
    csr = tmp_path / "pcie_x4.csr"
    csr.write_text("upar_write_driver(0x808760,0x0041C010)\n")
    r = _run_fresh(f"""
soc = target.BaseSoC(eth_ports={eth_ports!r}, with_pcie=True, pcie_serdes_csr={str(csr)!r})
names = ("ethphy", "ethphy0", "ethphy1", "ethphy2", "ethmac0", "ethmac1", "ethmac2",
    "pcie_dma0", "pcie_dma1", "pcie_dma2", "rj45_rx_clk_freq")
print(json.dumps(dict(
    modules = [n for n in names if hasattr(soc, n)],
    phys    = [type(phy).__name__ for phy in soc.ethphys],
    twice   = len(soc._submodules) - len({{id(m) for _, m in soc._submodules}}),
    mem_map = {{n: soc.mem_map.get(n) for n in ("ethmac0", "ethmac1", "ethmac2")}},
    q1      = soc.pcie_phy.q1_lanes,
    csr_aw  = soc.csr.address_width,
    ephy    = any(isinstance(s, target.Instance) and s.of == "CLKDIV" for s in soc.crg._fragment.specials),
    speeds  = [hasattr(phy, "link_state_rx") for phy in soc.ethphys],
)))
""")
    nsfps = 2 if isinstance(sfp, list) else 1
    phys  = [f"ethphy{i}" for i in range(nsfps + 1)]
    macs  = [f"ethmac{i}" for i in range(nsfps + 1)]
    dmas  = [f"pcie_dma{i}" for i in range(nsfps + 1)]
    assert r["modules"] == phys + macs + dmas + ["rj45_rx_clk_freq"]
    assert r["phys"] == ["GW5_1000BASEX"]*nsfps + ["LiteEthPHYRGMII"]
    assert r["twice"] == 0 # A module registered twice has a second set of CSRs, not connected.
    assert r["q1"] == (sfp if isinstance(sfp, list) else [sfp])
    assert r["csr_aw"] == 15
    # The RJ45 PHY takes its 25 MHz reference from the FPGA, and its MAC follows the speed of the link.
    assert r["ephy"]
    assert r["speeds"] == [False]*nsfps + [True]
    if nsfps == 2:
        assert r["mem_map"] == {"ethmac0": 0x2_0000, "ethmac1": 0x4_0000, "ethmac2": 0x6_0000}


def test_pcie_nic_on_both_sfp_ports_at_2500basex(tmp_path):
    csr = tmp_path / "pcie_x4.csr"
    csr.write_text("upar_write_driver(0x808760,0x0041C010)\nupar_write_driver(0x9003a6,0x00410000)\n")
    r = _run_fresh(f"""
soc = target.BaseSoC(eth_ports="sfp0,sfp1", sfp_phy="2500basex", with_pcie=True,
    pcie_serdes_csr={str(csr)!r})
print(json.dumps(dict(
    tcl     = soc.platform.toolchain.additional_tcl_commands,
    phys    = [type(p).__name__ for p in soc.ethphys],
    dw      = [p.dw for p in soc.ethphys],
    q1      = soc.pcie_phy.q1_lanes,
    tx_data = [len(soc.pcie_phy.ip_params[f"i_Customized_PHY_Top_q1_ln{{n}}_tx_data_i"]) for n in (0, 1)],
)))
""")
    assert r["phys"] == ["GW5_2500BASEX"]*2 and r["dw"] == [32, 32]
    assert r["q1"] == [0, 1] and r["tx_data"] == [80, 80]
    tcl = r["tcl"]
    assert [c for c in tcl if c.startswith("set_csr")] == ["set_csr gw5_pcie_2500basex.csr"]
    content = next(c for c in tcl if c.startswith("puts -nonewline $serdes_csr"))
    # Both lanes' PLLs at 3.125 Gb/s (as generated from serdes_2500_toml()), then PCIe Q0.
    assert "0x90a00c,0x107D0208" in content and "0x90a20c,0x107D0208" in content
    assert content.index("0x90a20c") < content.index("0x808760,0x0041C010")
    assert "0x9003a6" not in content


@pytest.mark.parametrize("sfp_phy,phy,cpll,name", [
    ("10gbaser", "GW5_10GBASER", "0x10A50408", "10GBASE-R"),
    ("5gbaser",  "GW5_5GBASER",  "0x10A50808", "5GBASE-R"),
])
def test_pcie_nic_on_both_sfp_ports_at_baser(tmp_path, sfp_phy, phy, cpll, name):
    csr = tmp_path / "pcie_x4.csr"
    csr.write_text("upar_write_driver(0x808760,0x0041C010)\nupar_write_driver(0x9003a6,0x00410000)\n")
    r = _run_fresh(f"""
soc = target.BaseSoC(eth_ports="sfp0,sfp1", sfp_phy={sfp_phy!r}, with_pcie=True,
    pcie_serdes_csr={str(csr)!r}, with_spi_flash=True, eth_rx_slots=8, eth_tx_slots=16)
params = soc.pcie_phy.ip_params
drp    = "PCIE_Controller_Top_pcie_tl_drp_"
names  = ("ethmac0", "ethmac1", "pcie_dma0", "pcie_dma1", "sfp0_link_up_events", "sfp1_tx_clk_freq",
    "sfp1_rx_clk_freq", "spiflash_mmap", "reload")
print(json.dumps(dict(
    tcl     = soc.platform.toolchain.additional_tcl_commands,
    modules = [n for n in names if not hasattr(soc, n)],
    phys    = [type(p).__name__ for p in soc.ethphys],
    q1      = soc.pcie_phy.q1_lanes,
    tx_data = [len(params[f"i_Customized_PHY_Top_q1_ln{{n}}_tx_data_i"]) for n in (0, 1)],
    clks    = [params[f"o_Customized_PHY_Top_q1_ln{{n}}_tx_pcs_clkout_o"] is soc.ethphys[n].cd_eth_tx.clk
        for n in (0, 1)],
    quads   = sum(1 for p in soc.ethphys for s in p.pma._fragment.specials if getattr(s, "of", None) == "GTR12_QUAD"),
    csrs    = [hasattr(p, "_serdes_status") and hasattr(p, "_link_resets") for p in soc.ethphys],
    ident   = soc.identifier.mem.init,
    slots   = [soc.ethmac1.rx_slots.constant, soc.ethmac1.tx_slots.constant],
    place   = soc.platform.toolchain.options["place_option"],
    drp     = [params[f"i_{{drp}}addr_i"] is soc.serdes_drp.drp_addr, params[f"o_{{drp}}rddata_o"] is soc.serdes_drp.drp_rdata],
    flash   = soc.bus.slaves["spiflash"] is soc.spiflash_register.master,
)))
""")
    assert r["modules"] == [] and r["phys"] == [phy]*2 and r["csrs"] == [True, True]
    assert r["slots"] == [8, 16] and r["place"] == 3
    assert r["drp"] == [True, True] and r["flash"]
    # Both lanes in the PCIe SerDes wrapper, on their full 80-bit ports.
    assert r["q1"] == [0, 1] and r["quads"] == 0
    assert r["tx_data"] == [80, 80] and r["clks"] == [True, True]
    assert name in "".join(map(chr, r["ident"]))
    tcl = r["tcl"]
    assert [c for c in tcl if c.startswith("set_csr")] == [f"set_csr gw5_pcie_{sfp_phy}.csr"]
    assert sum(c.startswith("puts -nonewline $serdes_csr") for c in tcl) == 1
    content = next(c for c in tcl if c.startswith("puts -nonewline $serdes_csr"))
    # Both lanes' PLLs, Q1 REFCLK0 (125 MHz), then PCIe Q0.
    assert f"0x90a00c,{cpll}" in content and f"0x90a20c,{cpll}" in content
    assert "0x908760,0x00015010" in content
    assert content.index("0x90a20c") < content.index("0x808760,0x0041C010")
    assert "0x9003a6" not in content and "0x808708" not in content


@pytest.mark.parametrize("sfp_phy", ["10gbaser", "5gbaser"])
def test_combined_baser_configuration_gives_pcie_the_writes_of_2500basex(sfp_phy):
    """PCIe access (and the flash update over it) must not depend on the SFP line standard."""
    from litex_wr_nic.gateware.gw5_q1_10g_config import serdes_baser_csr
    linerate = target.TANG_SFP_PHYS[sfp_phy][0].linerate
    pcie = ("upar_write_driver(0x808760,0x0041C010)\n"
            "upar_write_driver(0x90882c,0x01000300)\n"
            "upar_write_driver(0xb000cc,0x02000000)\n")
    def outside_q1(lane_csr):
        writes = target._upar_write.findall(target.combine_serdes_csr(pcie, lane_csr))
        return [(a, v) for a, v in writes if int(a, 16) >> 20 != 0x9]
    assert outside_q1(serdes_baser_csr(linerate)) == outside_q1(target.serdes_2500_csr)


@pytest.mark.parametrize("sfp_phy", ["2500basex", "5gbaser", "10gbaser"])
def test_multi_gigabit_needs_both_sfp_ports_and_pcie(tmp_path, sfp_phy):
    csr = tmp_path / "pcie_x4.csr"
    csr.write_text("upar_write_driver(0x808760,0x0041C010)\n")
    for eth_ports in ("sfp0", "sfp1", "sfp0,rj45"):
        with pytest.raises(ValueError, match=f"sfp-phy {sfp_phy} is only supported on both"):
            target.BaseSoC(eth_ports=eth_ports, sfp_phy=sfp_phy, with_pcie=True, pcie_serdes_csr=str(csr))
    with pytest.raises(ValueError, match=f"sfp-phy {sfp_phy} is only supported on both"):
        target.BaseSoC(eth_ports="sfp0", sfp_phy=sfp_phy)
    with pytest.raises(ValueError, match="several Ethernet ports"):
        target.BaseSoC(eth_ports="sfp0,sfp1", sfp_phy=sfp_phy)
    with pytest.raises(ValueError, match="no SFP port"):
        target.BaseSoC(eth_ports="rj45", sfp_phy=sfp_phy, with_pcie=True)
    with pytest.raises(ValueError, match="pcie-serdes-csr"):
        target.BaseSoC(eth_ports="sfp0,sfp1", sfp_phy=sfp_phy, with_pcie=True)


def test_prbs_needs_a_baser_phy(tmp_path):
    csr = tmp_path / "pcie_x4.csr"
    csr.write_text("upar_write_driver(0x808760,0x0041C010)\n")
    with pytest.raises(ValueError, match="with-prbs"):
        target.BaseSoC(eth_ports="sfp0,sfp1", with_pcie=True, pcie_serdes_csr=str(csr), with_prbs=True)


_MET = [("Recovery", 0.3, "sys_clk"), ("Removal", 0.2, "sys_clk")]

_SDC = """create_clock -name clk50 -period 20.0 [get_ports {clk50}]
create_clock -name eth_rx_clk -period 5.967 [get_nets {eth_rx_clk}]
create_generated_clock -name sys_clk -source [get_ports {clk50}] -divide_by 30000 -multiply_by 48600 [get_pins {PLL/CLKOUT0}]
set_false_path -from [get_clocks {eth_rx_clk}] -to [get_clocks {sys_clk}]"""

def _timing_report(output_dir, setup, hold, fmax=81.5, paths=_MET, sdc=_SDC):
    """paths: (table, slack, from clock)."""
    pnr = output_dir / "gateware" / "impl" / "pnr"
    pnr.mkdir(parents=True)
    if sdc is not None:
        (output_dir / "gateware" / "top.sdc").write_text(sdc)
    content = "".join(f"""<tr>
<td class="label">Numbers of {name} Violated Endpoints</td>
<td>{n}</td>
</tr>
""" for name, n in (("Setup", setup), ("Hold", hold)) if n is not None)
    for clock, constraint, reached in (("clk50", 50, 363.7), ("eth_rx_clk", 167.588, 170.1), ("sys_clk", 81, fmax)):
        style    = ' style="color: #FF0000;" class = "error"' if reached < constraint else ""
        content += f"""<tr>
<td>6</td>
<td>{clock}</td>
<td>{constraint:.3f}(MHz)</td>
<td{style}>{reached:.3f}(MHz)</td>
<td>7</td>
</tr>
"""
    for table in ("Setup", "Hold", "Recovery", "Removal"):
        content += f"""<h3><a name="{table}_Slack_Table">{table} Paths Table</a></h3>\n<table class="detail_table">\n"""
        content += "".join(f"""<tr>
<td>1</td>
<td>{slack:.3f}</td>
<td>a_s0/Q</td>
<td>b_s0/D</td>
<td>{clock}:[R]</td>
<td>sys_clk:[R]</td>
</tr>
""" for name, slack, clock in paths if name == table) + "</table>\n"
    (pnr / "project_tr_content.html").write_text(content)


@pytest.mark.parametrize("setup,hold,error", [
    (0,  0,    None),
    (48, 0,    "48 setup and 0 hold"),
    (0,  3,    "0 setup and 3 hold"),
    (0,  None, "No setup/hold summary"),
])
def test_timing_check(tmp_path, setup, hold, error):
    _timing_report(tmp_path, setup, hold)
    if error is None:
        target.check_timing(tmp_path)
    else:
        with pytest.raises(ValueError, match=error):
            target.check_timing(tmp_path)


_SETUP = ("Setup", -0.055, "sys_clk")

@pytest.mark.parametrize("report,margin,error", [
    (dict(setup=2, hold=0, fmax=80.6, paths=[_SETUP]*2 + _MET), 8, None),
    (dict(setup=2, hold=0, fmax=80.6, paths=[_SETUP]*2 + _MET), 0, "2 setup"),
    (dict(setup=2, hold=0, fmax=74.9, paths=[_SETUP]*2 + _MET), 8, "2 setup"),
    (dict(setup=2, hold=1, fmax=80.6, paths=[_SETUP]*2 + _MET), 8, "1 hold"),
    (dict(setup=2, hold=0, fmax=80.6, paths=[_SETUP, ("Setup", -0.055, "clk50")] + _MET), 8, "between two clocks"),
    (dict(setup=3, hold=0, fmax=80.6, paths=[_SETUP]*2 + _MET), 8, "only 2 of the 3"),
    (dict(setup=0, hold=0, fmax=81.5, paths=[("Setup", 0.1, "clk50")] + _MET), 8, None),
    (dict(setup=0, hold=0, fmax=81.5, paths=[_MET[0], ("Recovery", -0.1, "sys_clk"), _MET[1]]), 8, "recovery violated"),
    (dict(setup=0, hold=0, fmax=81.5, paths=[_MET[0], ("Removal",  -0.1, "sys_clk")]), 0, "removal violated"),
    (dict(setup=0, hold=0, fmax=81.5, paths=_MET[1:]), 0, "no recovery path"),
    (dict(setup=0, hold=0, fmax=81.5, paths=_MET[:1]), 0, "no removal path"),
])
def test_timing_check_with_a_margin(tmp_path, report, margin, error):
    """81 MHz constraint for a 75 MHz clock: the real frequency has to be met."""
    _timing_report(tmp_path, **report)
    if error is None:
        target.check_timing(tmp_path, margin)
    else:
        with pytest.raises(ValueError, match=f"Timing not met.*{error}"):
            target.check_timing(tmp_path, margin)


_SYS_ROW = re.compile(r"<tr>\s*<td>6</td>\s*<td>sys_clk</td>.*?</tr>", re.DOTALL)

@pytest.mark.parametrize("violated", [False, True])
@pytest.mark.parametrize("doctor,error", [
    (lambda c: _SYS_ROW.sub("", c),                                "no frequency reported for sys_clk"),
    (lambda c: _SYS_ROW.sub("", c) +
        "<h4>No timing paths to get frequency of sys_clk!</h4>",   "no frequency reported for sys_clk"),
    (lambda c: c.replace("81.500(MHz)", "--"),                     "no frequency reported for sys_clk"),
    (lambda c: c.replace("81.500(MHz)", "nan(MHz)"),               "no frequency reported for sys_clk"),
    (lambda c: c.replace("81.500(MHz)", ".(MHz)"),                 "no frequency reported for sys_clk"),
    (lambda c: c.replace("<td>sys_clk</td>", "<td>sys_clk_1</td>"), "no frequency reported for sys_clk"),
    (lambda c: re.sub(r"[\d.]+\(MHz\)", "--", c),                  "clk50.*eth_rx_clk.*sys_clk"),
    # Constraint not applied (Gowin's default clock).
    (lambda c: c.replace("167.588(MHz)", "100.000(MHz)"),          "eth_rx_clk constrained to 100.0 MHz instead of 167.588"),
])
def test_timing_check_needs_every_constrained_clock(tmp_path, doctor, error, violated):
    """A report that misses a clock does not list its violations: refuse it, also with none listed."""
    _timing_report(tmp_path, setup=int(violated), hold=0, paths=[_SETUP]*violated + _MET)
    target.check_timing(tmp_path, 8) # Accepted before.
    report   = tmp_path / "gateware" / "impl" / "pnr" / "project_tr_content.html"
    content  = report.read_text()
    doctored = doctor(content)
    assert doctored != content
    report.write_text(doctored)
    with pytest.raises(ValueError, match=f"Timing not met.*{error}"):
        target.check_timing(tmp_path, 8)


@pytest.mark.parametrize("sdc,error", [
    (None,                                                             "No clock constraint"),
    ("set_false_path -from [get_clocks {a}] -to [get_clocks {b}]",      "No clock constraint"),
    (_SDC + "\ncreate_clock -period 8.0 [get_nets {other}]",            "Clock constraint not understood"),
    (_SDC.replace("-source [get_ports {clk50}]", "-source [get_nets {x}]"), "Clock constraint not understood"),
])
def test_timing_check_needs_the_constraints(tmp_path, sdc, error):
    _timing_report(tmp_path, 0, 0, sdc=sdc)
    with pytest.raises(ValueError, match=error):
        target.check_timing(tmp_path)


def test_constrained_clocks(tmp_path):
    """The clocks as LiteX writes them, after tighten_clocks."""
    _timing_report(tmp_path, 0, 0)
    assert target.constrained_clocks(tmp_path) == pytest.approx({"clk50": 50, "eth_rx_clk": 167.588, "sys_clk": 81}, rel=1e-5)


def test_tighten_clocks():
    class Toolchain:
        clocks           = {"eth": [6.206, None]}
        generated_clocks = [("sys", "clk50", 30, 45, None, "PLL/CLKOUT0")]
    target.tighten_clocks(Toolchain, 4)
    assert Toolchain.clocks == {"eth": [5.967, None]}
    assert Toolchain.generated_clocks == [("sys", "clk50", 30000, 46800, None, "PLL/CLKOUT0")]


def test_eth_ports_are_checked():
    # Several ports need PCIe; the RJ45 port comes last; only the dock's connectors; no repeats.
    with pytest.raises(ValueError, match="several Ethernet ports"):
        target.BaseSoC(eth_ports="sfp0,rj45")
    with pytest.raises(ValueError, match="then rj45"):
        target.BaseSoC(eth_ports="rj45,sfp0", with_pcie=True)
    with pytest.raises(ValueError, match="sfp0 before sfp1"):
        target.BaseSoC(eth_ports="sfp1,sfp0", with_pcie=True)
    with pytest.raises(ValueError, match="sfp2 is not an Ethernet port"):
        target.BaseSoC(eth_ports="sfp2")
    with pytest.raises(ValueError, match="twice"):
        target.BaseSoC(eth_ports="sfp0,sfp0", with_pcie=True)


def test_both_sfp_ports_need_pcie():
    with pytest.raises(ValueError):
        target.BaseSoC(eth_ports="sfp0,sfp1")


def test_dual_lane_configuration_matches_the_single_lane_ones():
    """Each lane's own registers end as in LiteEth's configuration for that lane alone."""
    from liteeth.phy.serial.basex.pma.gw5_config import _serdes_csr
    from litex_wr_nic.gateware.gw5_q1_dual_config import dual_serdes_csr, dual_serdes_toml
    def final(csr):
        return {int(a, 16): int(v, 16) for a, v in target._upar_write.findall(csr)}
    dual = final(dual_serdes_csr)
    for lane in (0, 1):
        single = final(_serdes_csr[lane])
        # Lane blocks: PCS (0x909000), CPLL (0x90a000), PMA (0x908200).
        ranges = [(0x909000 + 0x200*lane, 0x200), (0x90a000 + 0x200*lane, 0x200),
            (0x908200 + 0x100*lane, 0x100)]
        regs = [r for r in single if any(base <= r < base + size for base, size in ranges)]
        assert len(regs) > 50
        for reg in regs:
            assert dual[reg] == single[reg], hex(reg)
    assert "[q1.ln0]" in dual_serdes_toml() and "[q1.ln1]" in dual_serdes_toml()
    assert dual_serdes_toml().count("enable = true") >= 3 # Q1 and both lanes.


@pytest.mark.parametrize("sfp", [0, 1])
def test_sfp_link_check_is_unchanged(sfp):
    soc = target.BaseSoC(eth_ports=f"sfp{sfp}")
    assert soc.sys_clk_freq == 50e6
    assert not hasattr(soc, "pcie_phy")
    for name in ("link_up_events", "link_down_events", "tx_clk_freq", "rx_clk_freq"):
        assert hasattr(soc, name), name
    # The PHY resets itself when the link stays down.
    assert soc.ethphy.link_down_reset is not None and hasattr(soc.ethphy, "_link_resets")


def test_spi_flash_option_adds_the_reload_csr():
    soc = target.BaseSoC(eth_ports="rj45", with_spi_flash=True)
    assert hasattr(soc, "spiflash_mmap") and hasattr(soc, "reload")
    assert not hasattr(target.BaseSoC(eth_ports="rj45"), "reload")


def test_fpga_reload_pulses_reconfig_n_after_the_delay():
    from litex.gen.sim import run_simulation
    dut = FPGAReload(sys_clk_freq=1000, delay=0.05, pulse=0.01) # 50 cycles, then 10.
    trace = []
    def gen():
        yield from dut.reconfig.write(0x12) # Wrong key: no reload.
        for _ in range(80):
            trace.append((yield dut.active))
            yield
        yield from dut.reconfig.write(0xac)
        for _ in range(80):
            trace.append((yield dut.active))
            yield
    run_simulation(dut, gen())
    assert sum(trace[:80]) == 0
    second = trace[80:]
    assert sum(second) == 10
    start = second.index(1)
    assert 48 <= start <= 53 and second[start:start + 10] == [1]*10


def test_fpga_reload_pin_is_released_at_power_up():
    """RECONFIG_N must not depend on a register's power-up value (reload loop at wake-up)."""
    from migen.fhdl.verilog import convert
    dut = FPGAReload(sys_clk_freq=1000)
    v = str(convert(dut, ios={dut.active}))
    assert "assign active" in v and "reg active" not in v


def test_rgmii_link_check_measures_the_receive_clock():
    soc = target.BaseSoC(eth_ports="rj45")
    assert hasattr(soc, "rx_clk_freq") and not hasattr(soc, "tx_clk_freq")
    assert not hasattr(soc, "pcie_phy")


def test_rj45_port_follows_the_speed_of_the_link(tmp_path):
    r = _run_fresh(f"""
soc = target.BaseSoC(eth_ports="rj45", with_pcie=True)
soc.platform.output_dir = {str(tmp_path)!r}
soc.finalize()
print(json.dumps(dict(
    csrs = [csr.name for csr in soc.csr_regions["ethphy"].obj],
    gap  = soc.ethphy.tx_gap_cycles is soc.ethphy.tx_gap.cycles,
)))
""")
    assert "rx_inband_status" in r["csrs"] # Link, speed and duplex, for the checks on hardware.
    assert r["gap"] # The MAC counts the gap between two frames in cycles of the speed.


def test_pcie_options_need_pcie(tmp_path):
    for kwargs in (dict(with_events=True), dict(with_pcie_analyzer=True), dict(pcie_serdes_csr="x4.csr")):
        with pytest.raises(ValueError, match="need --with-pcie"):
            target.BaseSoC(eth_ports="sfp0", **kwargs)


def test_rgmii_link_check_constrains_the_receive_clock(tmp_path):
    r = _run_fresh(f"""
soc = target.BaseSoC(eth_ports="rj45")
from litex.soc.integration.builder import Builder
Builder(soc, output_dir={str(tmp_path)!r}, compile_software=False).build(run=False)
print(json.dumps(target.constrained_clocks({str(tmp_path)!r})))
""")
    assert sorted(r.values()) == [50, 125]


def test_spi_flash_clock_and_csr_space_of_a_single_port_nic(tmp_path):
    csr = tmp_path / "pcie_x4.csr"
    csr.write_text("upar_write_driver(0x808760,0x0041C010)\n")
    r = _run_fresh(f"""
soc = target.BaseSoC(eth_ports="sfp0", with_pcie=True, pcie_serdes_csr={str(csr)!r}, with_spi_flash=True)
soc.platform.output_dir = {str(tmp_path)!r}
soc.finalize()
phy = soc.spiflash_phy.spiflash_phy
print(json.dumps(dict(divisor=phy.clk_divisor.storage.reset.value, csr=soc.mem_map["ethmac0"])))
""")
    assert 75e6/(2*(r["divisor"] + 1)) <= 7.5e6
    assert r["csr"] == 0x0002_0000


def test_bitstreams_that_miss_timing_are_put_aside(tmp_path):
    pnr = tmp_path / "gateware/impl/pnr"
    pnr.mkdir(parents=True)
    names = [tmp_path / "gateware/board.fs", pnr / "project.fs", pnr / "project.bin"]
    for name in names:
        name.write_text("image")
    target.put_bitstreams_aside(tmp_path)
    assert not any(name.exists() for name in names)
    assert (pnr / "project.bin.timing_not_met").read_text() == "image"
    (pnr / "project.bin").write_text("older image")
    target.remove_bitstreams(tmp_path)
    assert not (pnr / "project.bin").exists()
