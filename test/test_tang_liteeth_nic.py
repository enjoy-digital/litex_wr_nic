#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Construction of tang_mega_138k_pro_liteeth_nic.py in each mode (no toolchain run)."""

import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]

spec   = importlib.util.spec_from_file_location("tang_liteeth_nic", ROOT / "tang_mega_138k_pro_liteeth_nic.py")
target = importlib.util.module_from_spec(spec)
spec.loader.exec_module(target)


def _run_fresh(code):
    """Run code in a fresh interpreter: litex_wr_nic.gateware.soc swaps LiteEth's MAC SRAM for its
    own at import time, which only works if no LiteEth MAC module was imported before (other test
    modules import them)."""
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
    assert f"set_csr {csr}" in r["tcl"]
    assert r["retime"] == 1
    # The PLL outputs are declared on its pins, the PCIe clock under LitePCIe's false-path name.
    assert r["clocks"]["pcie_clk"] == "PLL/CLKOUT1" and "PLL/CLKOUT0" in r["clocks"].values()


def test_sfp_and_pcie_need_the_pcie_serdes_configuration():
    with pytest.raises(ValueError, match="pcie-serdes-csr"):
        target.BaseSoC(eth_ports="sfp0", with_pcie=True)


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
    rj45    = soc.ethphys.index(soc.rj45_phy),
    mem_map = {{n: soc.mem_map.get(n) for n in ("ethmac0", "ethmac1", "ethmac2")}},
    q1      = soc.pcie_phy.q1_lanes,
    csr_aw  = soc.csr.address_width,
    ephy    = any(isinstance(s, target.Instance) and s.of == "CLKDIV" for s in soc.crg._fragment.specials),
)))
""")
    nsfps = 2 if isinstance(sfp, list) else 1
    phys  = [f"ethphy{i}" for i in range(nsfps + 1)]
    macs  = [f"ethmac{i}" for i in range(nsfps + 1)]
    dmas  = [f"pcie_dma{i}" for i in range(nsfps + 1)]
    assert r["modules"] == phys + macs + dmas + ["rj45_rx_clk_freq"]
    assert r["rj45"] == nsfps
    assert r["q1"] == (sfp if isinstance(sfp, list) else [sfp])
    assert r["csr_aw"] == 15
    # The RJ45 PHY takes its 25 MHz reference from the FPGA.
    assert r["ephy"]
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
    pcie_serdes_csr={str(csr)!r}, with_spi_flash=True, eth_rx_slots=8)
params = soc.pcie_phy.ip_params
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
)))
""")
    assert r["modules"] == [] and r["phys"] == [phy]*2 and r["csrs"] == [True, True]
    assert r["slots"] == [8, 4] and r["place"] == 3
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


def _timing_report(output_dir, setup, hold):
    pnr = output_dir / "gateware" / "impl" / "pnr"
    pnr.mkdir(parents=True)
    (pnr / "project_tr_content.html").write_text("".join(f"""<tr>
<td class="label">Numbers of {name} Violated Endpoints</td>
<td>{n}</td>
</tr>
""" for name, n in (("Setup", setup), ("Hold", hold)) if n is not None))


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


def test_5gbaser_build_needs_an_explicit_override(tmp_path):
    csr = tmp_path / "pcie_x4.csr"
    csr.write_text("upar_write_driver(0x808760,0x0041C010)\n")
    r = subprocess.run([sys.executable, ROOT / "tang_mega_138k_pro_liteeth_nic.py", "--build", "--with-pcie",
        "--eth-ports=sfp0,sfp1", "--sfp-phy=5gbaser", f"--pcie-serdes-csr={csr}", "--skip-software-headers",
        f"--output-dir={tmp_path / 'build'}"], cwd=ROOT, capture_output=True, text=True)
    assert r.returncode == 2 and "5gbaser does not meet timing yet" in r.stderr
    assert not (tmp_path / "build").exists()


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
    dut = target.FPGAReload(sys_clk_freq=1000, delay=0.05, pulse=0.01) # 50 cycles, then 10.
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
    dut = target.FPGAReload(sys_clk_freq=1000)
    v = str(convert(dut, ios={dut.active}))
    assert "assign active" in v and "reg active" not in v


def test_rgmii_link_check_measures_the_receive_clock():
    soc = target.BaseSoC(eth_ports="rj45")
    assert hasattr(soc, "rx_clk_freq") and not hasattr(soc, "tx_clk_freq")
    assert not hasattr(soc, "pcie_phy")
