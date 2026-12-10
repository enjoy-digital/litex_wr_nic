#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2024 Warsaw University of Technology
# Copyright (c) 2024 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import os
import subprocess

from litex.build import tools

# WR Core Init -------------------------------------------------------------------------------------

WR_CORES_URL    = "https://gitlab.com/ohwr/project/wr-cores.git"
WR_CORES_BRANCH = "master"
WR_CORES_SHA1   = "8cc5e53275d229fbbf50b96a6ae4cb9c87626d53"
WR_SUBSYSTEM_VHD = "wr-cores/modules/wrc_core/xwr_subsystem.vhd"
WR_PPS_GEN_VHD   = "wr-cores/modules/wr_pps_gen/xwr_pps_gen.vhd"
WR_CLOCK_MONITOR_VHD = "wr-cores/ip_cores/general-cores/modules/wishbone/wb_clock_monitor/xwb_clock_monitor.vhd"
WR_CORE_VHD      = "wr-cores/modules/wrc_core/xwr_core.vhd"
WR_BOARD_VHD     = "wr-cores/board/common/xwrc_board_common.vhd"
WR_DIAGS_VHD     = "wr-cores/modules/wrc_core/wrc_diags_dpram.vhd"

def wr_core_init():
    """Initialize the pinned upstream tree and reject stale build checkouts."""
    if not os.path.exists("wr-cores"):
        subprocess.run(["git", "clone", WR_CORES_URL, "wr-cores"], check=True)
        subprocess.run(["git", "checkout", "--detach", WR_CORES_SHA1],
            cwd="wr-cores", check=True)
        subprocess.run(["git", "submodule", "update", "--init", "--recursive"],
            cwd="wr-cores", check=True)
    if "SKIP_WR_CORES_CHECK" in os.environ:
        return
    revision = subprocess.check_output(["git", "rev-parse", "HEAD"],
        cwd="wr-cores", text=True).strip()
    if revision != WR_CORES_SHA1:
        raise RuntimeError(f"wr-cores is at {revision}, expected {WR_CORES_SHA1}. "
            "Move the existing wr-cores directory aside and rebuild to initialize the pinned sources.")
    submodules = subprocess.check_output(["git", "submodule", "status", "--recursive"],
        cwd="wr-cores", text=True)
    if any(line[:1] in ("-", "+", "U") for line in submodules.splitlines()):
        raise RuntimeError("wr-cores submodules do not match the pinned upstream revisions; "
            "run git -C wr-cores submodule update --init --recursive.")

def patch_wr_subsystem_mux_class():
    # Keep upstream xwr_subsystem and patch only the class mask needed by LiteX-WR-NIC.
    tools.replace_in_file(
        WR_SUBSYSTEM_VHD,
        'mux_class_i(1) => x"f0");',
        'mux_class_i(1) => x"ff");'
    )

def patch_wr_pps_gen_iob():
    # Keep the existing WR PPS register but ask Vivado to pack it into the output IOB.
    tools.replace_in_file(
        WR_PPS_GEN_VHD,
        """  signal pps_out_int   : std_logic;
  signal pps_in_refclk : std_logic;""",
        """  signal pps_out_int   : std_logic;
  signal pps_out_reg   : std_logic;
  signal pps_in_refclk : std_logic;

  attribute IOB : string;
  attribute IOB of pps_out_reg : signal is "TRUE";"""
    )
    tools.replace_in_file(
        WR_PPS_GEN_VHD,
        """begin  -- behavioral
  U_Sync_pps_refclk""",
        """begin  -- behavioral
  pps_out_o <= pps_out_reg;

  U_Sync_pps_refclk"""
    )
    tools.replace_in_file(
        WR_PPS_GEN_VHD,
        "        pps_out_o <= '0';",
        "        pps_out_reg <= '0';"
    )
    tools.replace_in_file(
        WR_PPS_GEN_VHD,
        "        pps_out_o <= pps_out_int;",
        "        pps_out_reg <= pps_out_int;"
    )

def patch_wr_clock_monitor_presc_cdc():
    # cr_presc_o is written on clk_sys_i; synchronize it before using it in each measured clock domain.
    tools.replace_in_file(
        WR_CLOCK_MONITOR_VHD,
        """    presc_cnt  : unsigned(4 downto 0);
    clk_in     : std_logic;""",
        """    presc_cnt   : unsigned(4 downto 0);
    presc_value : std_logic_vector(7 downto 0);
    clk_in      : std_logic;"""
    )
    tools.replace_in_file(
        WR_CLOCK_MONITOR_VHD,
        """  gen2 : for i in 0 to g_num_clocks generate

    p_clk_prescaler""",
        """  gen2 : for i in 0 to g_num_clocks generate

    U_Sync_Presc : gc_sync_register
      generic map (
        g_width => 8)
      port map (
        clk_i     => clks(i).clk_in,
        rst_n_a_i => rst_n_a,
        d_i       => regs_out.cr_presc_o,
        q_o       => clks(i).presc_value);

    p_clk_prescaler"""
    )
    tools.replace_in_file(
        WR_CLOCK_MONITOR_VHD,
        "        if(clks(i).presc_cnt = unsigned(regs_out.cr_presc_o)) then",
        "        if(clks(i).presc_cnt = unsigned(clks(i).presc_value(4 downto 0))) then"
    )

def _replace_once(path, before, after, intermediate=None):
    """Apply a pinned-source patch once and fail clearly on signature drift.

    ``intermediate`` lets a checkout whose ignored wr-cores tree was already
    patched by the CPU-memory branch migrate to the combined CPU patch.
    """
    with open(path, "r", encoding="utf-8") as f:
        contents = f.read()
    if after in contents:
        return
    candidates = [before]
    if intermediate is not None:
        candidates.append(intermediate)
    matches = [candidate for candidate in candidates if contents.count(candidate) == 1]
    if len(matches) != 1:
        raise RuntimeError(f"WR-core patch signature mismatch in {path}: {before[:80]!r}")
    with open(path, "w", encoding="utf-8") as f:
        f.write(contents.replace(matches[0], after, 1))

def patch_wr_gtx_clocking():
    """Allow the pinned GTX PHY to use a fabric reference and board polarity."""
    directory = "wr-cores/platform/xilinx/7Series/GTXE2/"
    phy = directory + "wr_gtx_phy_family7.vhd"
    channel = directory + "whiterabbit_gtxe2_channel_wrapper_gt.vhd"
    generics = ("g_use_gtgrefclk : boolean := false;\n"
                "        txpolarity : bit := '0';\n"
                "        rxpolarity : bit := '0';\n        ")
    _replace_once(phy, "g_simulation         : integer := 0",
        generics + "g_simulation         : integer := 0")
    for path in (phy, channel):
        _replace_once(path, "GT_SIM_GTRESET_SPEEDUP    : string",
            generics + "GT_SIM_GTRESET_SPEEDUP    : string")
    _replace_once(phy, 'GT_SIM_GTRESET_SPEEDUP    =>  "TRUE",',
        'g_use_gtgrefclk => g_use_gtgrefclk,\n'
        '       txpolarity => txpolarity,\n'
        '       rxpolarity => rxpolarity,\n'
        '       GT_SIM_GTRESET_SPEEDUP    =>  "TRUE",')
    _replace_once(channel, "--******************************** Main Body of Code",
        "signal gtrefclk0, gtgrefclk : std_logic;\n"
        "    signal cpllrefclksel : std_logic_vector(2 downto 0);\n\n"
        "--******************************** Main Body of Code")
    _replace_once(channel, "    tied_to_ground_i                    <= '0';",
        "    -- UG476: fabric references use GTGREFCLK and CPLLREFCLKSEL=111.\n"
        "    gtrefclk0 <= GTREFCLK0_IN when not g_use_gtgrefclk else '0';\n"
        "    gtgrefclk <= GTREFCLK0_IN when g_use_gtgrefclk else '0';\n"
        '    cpllrefclksel <= "111" when g_use_gtgrefclk else "001";\n\n'
        "    tied_to_ground_i                    <= '0';")
    # Ready reaches the RX PCS directly. Release it on the recovered clock,
    # instead of routing raw GTX reset/lock status into all PCS state resets.
    # A stopped clock must not prevent loss of readiness from propagating.
    _replace_once(phy, "  rdy_o            <= everything_ready;",
        "  U_Sync_ready_rx : entity work.gc_sync\n"
        "    port map (\n"
        "      clk_i     => rx_rec_clk,\n"
        "      rst_n_a_i => everything_ready,\n"
        "      d_i       => '1',\n"
        "      q_o       => rdy_o);")
    for before, after in (
        ('CPLLREFCLKSEL                   =>      "001"', 'CPLLREFCLKSEL                   =>      cpllrefclksel'),
        ('GTGREFCLK                       =>      tied_to_ground_i', 'GTGREFCLK                       =>      gtgrefclk'),
        ('GTREFCLK0                       =>      GTREFCLK0_IN', 'GTREFCLK0                       =>      gtrefclk0'),
        ('RXPOLARITY                      =>      tied_to_ground_i', 'RXPOLARITY                      =>      to_stdulogic(rxpolarity)'),
        ('TXPOLARITY                      =>      tied_to_ground_i', 'TXPOLARITY                      =>      to_stdulogic(txpolarity)'),
    ):
        _replace_once(channel, before, after)


def patch_wr_diags_control_word():
    # WR diagnostic v2 has VER at 0 and CTRL at byte offset 4. Allowing writes
    # to word 0 corrupts the version while silently discarding snapshot requests.
    _replace_once(WR_DIAGS_VHD,
        "unsigned(slave_user_i.adr(f_log2_size(g_size)+1 downto 2) ) = 0",
        "unsigned(slave_user_i.adr(f_log2_size(g_size)+1 downto 2) ) = 1")


def patch_wr_external_cpu_memory():
    """Propagate optional external WR CPU interfaces through wr-cores."""
    _replace_once(
        WR_CORE_VHD,
        """    g_dpram_size                : integer                        := 131072/4;  --in 32-bit words
    g_use_platform_specific_dpram""",
        """    g_dpram_size                : integer                        := 131072/4;  --in 32-bit words
    g_external_cpu_memory        : boolean                        := false;
    g_external_cpu               : boolean                        := false;
    g_use_platform_specific_dpram""",
        """    g_dpram_size                : integer                        := 131072/4;  --in 32-bit words
    g_external_cpu_memory        : boolean                        := false;
    g_use_platform_specific_dpram"""
    )
    _replace_once(
        WR_CORE_VHD,
        """    aux_diag_o    : out t_generic_word_array(g_diag_rw_size-1 downto 0);

    link_ok_o : out std_logic""",
        """    aux_diag_o    : out t_generic_word_array(g_diag_rw_size-1 downto 0);

    cpu_mem_o       : out t_wishbone_master_out;
    cpu_mem_i       : in  t_wishbone_master_in := cc_dummy_master_in;
    cpu_mem_ready_i : in  std_logic := '1';

    cpu_ext_master_i : in  t_wishbone_master_out := cc_dummy_master_out;
    cpu_ext_master_o : out t_wishbone_master_in;
    cpu_ext_irq_o    : out std_logic;
    cpu_ext_reset_o  : out std_logic;

    link_ok_o : out std_logic""",
        """    aux_diag_o    : out t_generic_word_array(g_diag_rw_size-1 downto 0);

    cpu_mem_o       : out t_wishbone_master_out;
    cpu_mem_i       : in  t_wishbone_master_in := cc_dummy_master_in;
    cpu_mem_ready_i : in  std_logic := '1';

    link_ok_o : out std_logic"""
    )
    _replace_once(
        WR_CORE_VHD,
        """  U_CPU: entity work.wrc_urv_wrapper
    generic map (
      g_IRAM_SIZE => g_dpram_size,
      g_USE_BRAM_MACROS => g_dpram_use_bram_macro,
      g_IRAM_INIT => g_dpram_initf,
      g_CPU_ID => 0
      )
    port map (
      clk_sys_i    => clk_sys_i,
      rst_n_i      => rst_n_i,
      irq_i        => softpll_irq,
      dwb_o        => cpu_dwb_out,
      dwb_i        => cpu_dwb_in,
      host_slave_i => cpu_csr_wb_in,
      host_slave_o => cpu_csr_wb_out
      );""",
        """  cpu_ext_master_o <= cpu_dwb_in;
  cpu_ext_irq_o    <= softpll_irq;

  assert not (g_external_cpu and not g_external_cpu_memory)
    report "External WR CPU requires external CPU memory"
    severity failure;

  gen_private_cpu_memory : if not g_external_cpu and not g_external_cpu_memory generate
    cpu_mem_o       <= cc_dummy_master_out;
    cpu_ext_reset_o <= '0';

    U_CPU_PRIVATE: entity work.wrc_urv_wrapper
      generic map (
        g_IRAM_SIZE => g_dpram_size,
        g_USE_BRAM_MACROS => g_dpram_use_bram_macro,
        g_IRAM_INIT => g_dpram_initf,
        g_CPU_ID => 0)
      port map (
        clk_sys_i    => clk_sys_i,
        rst_n_i      => rst_n_i,
        irq_i        => softpll_irq,
        dwb_o        => cpu_dwb_out,
        dwb_i        => cpu_dwb_in,
        host_slave_i => cpu_csr_wb_in,
        host_slave_o => cpu_csr_wb_out);
  end generate;

  gen_external_cpu_memory : if not g_external_cpu and g_external_cpu_memory generate
    cpu_ext_reset_o <= '0';

    U_CPU_EXTERNAL: entity work.wrc_urv_external_memory
      generic map (
        g_CPU_ID => 0)
      port map (
        clk_sys_i      => clk_sys_i,
        rst_n_i        => rst_n_i,
        irq_i          => softpll_irq,
        memory_ready_i => cpu_mem_ready_i,
        cpu_mem_o      => cpu_mem_o,
        cpu_mem_i      => cpu_mem_i,
        dwb_o          => cpu_dwb_out,
        dwb_i          => cpu_dwb_in,
        host_slave_i   => cpu_csr_wb_in,
        host_slave_o   => cpu_csr_wb_out);
  end generate;

  gen_external_cpu : if g_external_cpu generate
    cpu_mem_o   <= cc_dummy_master_out;
    cpu_dwb_out <= cpu_ext_master_i;

    U_CPU_CONTROL: entity work.wrc_external_cpu_control
      port map (
        clk_sys_i    => clk_sys_i,
        rst_n_i      => rst_n_i,
        reset_o      => cpu_ext_reset_o,
        host_slave_i => cpu_csr_wb_in,
        host_slave_o => cpu_csr_wb_out);
  end generate;""",
        """  gen_private_cpu_memory : if not g_external_cpu_memory generate
    cpu_mem_o <= cc_dummy_master_out;

    U_CPU_PRIVATE: entity work.wrc_urv_wrapper
      generic map (
        g_IRAM_SIZE => g_dpram_size,
        g_USE_BRAM_MACROS => g_dpram_use_bram_macro,
        g_IRAM_INIT => g_dpram_initf,
        g_CPU_ID => 0)
      port map (
        clk_sys_i    => clk_sys_i,
        rst_n_i      => rst_n_i,
        irq_i        => softpll_irq,
        dwb_o        => cpu_dwb_out,
        dwb_i        => cpu_dwb_in,
        host_slave_i => cpu_csr_wb_in,
        host_slave_o => cpu_csr_wb_out);
  end generate;

  gen_external_cpu_memory : if g_external_cpu_memory generate
    U_CPU_EXTERNAL: entity work.wrc_urv_external_memory
      generic map (
        g_CPU_ID => 0)
      port map (
        clk_sys_i      => clk_sys_i,
        rst_n_i        => rst_n_i,
        irq_i          => softpll_irq,
        memory_ready_i => cpu_mem_ready_i,
        cpu_mem_o      => cpu_mem_o,
        cpu_mem_i      => cpu_mem_i,
        dwb_o          => cpu_dwb_out,
        dwb_i          => cpu_dwb_in,
        host_slave_i   => cpu_csr_wb_in,
        host_slave_o   => cpu_csr_wb_out);
  end generate;"""
    )

    _replace_once(
        WR_BOARD_VHD,
        """    g_dpram_size                : integer                        := 131072/4;
    g_interface_mode""",
        """    g_dpram_size                : integer                        := 131072/4;
    g_external_cpu_memory        : boolean                        := false;
    g_external_cpu               : boolean                        := false;
    g_interface_mode""",
        """    g_dpram_size                : integer                        := 131072/4;
    g_external_cpu_memory        : boolean                        := false;
    g_interface_mode"""
    )
    _replace_once(
        WR_BOARD_VHD,
        """    link_ok_o : out std_logic;

    aux_timing_serdes_locked_i""",
        """    link_ok_o : out std_logic;

    cpu_mem_o       : out t_wishbone_master_out;
    cpu_mem_i       : in  t_wishbone_master_in := cc_dummy_master_in;
    cpu_mem_ready_i : in  std_logic := '1';

    cpu_ext_master_i : in  t_wishbone_master_out := cc_dummy_master_out;
    cpu_ext_master_o : out t_wishbone_master_in;
    cpu_ext_irq_o    : out std_logic;
    cpu_ext_reset_o  : out std_logic;

    aux_timing_serdes_locked_i""",
        """    link_ok_o : out std_logic;

    cpu_mem_o       : out t_wishbone_master_out;
    cpu_mem_i       : in  t_wishbone_master_in := cc_dummy_master_in;
    cpu_mem_ready_i : in  std_logic := '1';

    aux_timing_serdes_locked_i"""
    )
    _replace_once(
        WR_BOARD_VHD,
        """      g_dpram_size                => g_dpram_size,
      g_interface_mode""",
        """      g_dpram_size                => g_dpram_size,
      g_external_cpu_memory        => g_external_cpu_memory,
      g_external_cpu               => g_external_cpu,
      g_interface_mode""",
        """      g_dpram_size                => g_dpram_size,
      g_external_cpu_memory        => g_external_cpu_memory,
      g_interface_mode"""
    )
    _replace_once(
        WR_BOARD_VHD,
        """      aux_diag_o                  => aux_diag_out,
      link_ok_o                   => link_ok);""",
        """      aux_diag_o                  => aux_diag_out,
      cpu_mem_o                   => cpu_mem_o,
      cpu_mem_i                   => cpu_mem_i,
      cpu_mem_ready_i             => cpu_mem_ready_i,
      cpu_ext_master_i            => cpu_ext_master_i,
      cpu_ext_master_o            => cpu_ext_master_o,
      cpu_ext_irq_o               => cpu_ext_irq_o,
      cpu_ext_reset_o             => cpu_ext_reset_o,
      link_ok_o                   => link_ok);""",
        """      aux_diag_o                  => aux_diag_out,
      cpu_mem_o                   => cpu_mem_o,
      cpu_mem_i                   => cpu_mem_i,
      cpu_mem_ready_i             => cpu_mem_ready_i,
      link_ok_o                   => link_ok);"""
    )

# WR Core Files ------------------------------------------------------------------------------------

cdir = os.path.abspath(os.path.dirname(__file__))
wr_core_files = []

    # WR Unmodified files.
    # ----------------------------------------------------------------------------------------------
wr_core_files += [
    # Common Packages.
    "wr-cores/board/common/wr_board_pkg.vhd",
    "wr-cores/board/common/xwrc_board_common.vhd",

    # Common Modules.
    "wr-cores/ip_cores/general-cores/modules/common/gc_async_counter_diff.vhd",
    "wr-cores/ip_cores/general-cores/modules/common/gc_crc_gen.vhd",
    "wr-cores/ip_cores/general-cores/modules/common/gc_edge_detect.vhd",
    "wr-cores/ip_cores/general-cores/modules/common/gc_extend_pulse.vhd",
    "wr-cores/ip_cores/general-cores/modules/common/gc_pulse_synchronizer.vhd",
    "wr-cores/ip_cores/general-cores/modules/common/gc_pulse_synchronizer2.vhd",
    "wr-cores/ip_cores/general-cores/modules/common/gc_reset.vhd",
    "wr-cores/ip_cores/general-cores/modules/common/gc_reset_multi_aasd.vhd",
    "wr-cores/ip_cores/general-cores/modules/common/gc_serial_dac.vhd",
    "wr-cores/ip_cores/general-cores/modules/common/gc_sync.vhd",
    "wr-cores/ip_cores/general-cores/modules/common/gc_sync_ffs.vhd",
    "wr-cores/ip_cores/general-cores/modules/common/gc_sync_register.vhd",
    "wr-cores/ip_cores/general-cores/modules/common/gencores_pkg.vhd",

    # RAMs Modules.
    "wr-cores/ip_cores/general-cores/modules/genrams/common/generic_shiftreg_fifo.vhd",
    "wr-cores/ip_cores/general-cores/modules/genrams/common/inferred_async_fifo.vhd",
    "wr-cores/ip_cores/general-cores/modules/genrams/common/inferred_async_fifo_dual_rst.vhd",
    "wr-cores/ip_cores/general-cores/modules/genrams/common/inferred_sync_fifo.vhd",
    "wr-cores/ip_cores/general-cores/modules/genrams/generic/generic_async_fifo.vhd",
    "wr-cores/ip_cores/general-cores/modules/genrams/generic/generic_async_fifo_dual_rst.vhd",
    "wr-cores/ip_cores/general-cores/modules/genrams/generic/generic_sync_fifo.vhd",
    "wr-cores/ip_cores/general-cores/modules/genrams/genram_pkg.vhd",
    "wr-cores/ip_cores/general-cores/modules/genrams/memory_loader_pkg.vhd",
    "wr-cores/ip_cores/general-cores/modules/genrams/xilinx/gc_shiftreg.vhd",
    "wr-cores/ip_cores/general-cores/modules/genrams/xilinx/generic_dpram.vhd",
    "wr-cores/ip_cores/general-cores/modules/genrams/xilinx/generic_dpram_dualclock.vhd",
    "wr-cores/ip_cores/general-cores/modules/genrams/xilinx/generic_dpram_sameclock.vhd",
    "wr-cores/ip_cores/general-cores/modules/genrams/xilinx/generic_dpram_split.vhd",

    # Peripherals Modules.
    "wr-cores/ip_cores/general-cores/modules/wishbone/wb_clock_monitor/clock_monitor_wb.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wb_clock_monitor/clock_monitor_wbgen2_pkg.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wb_clock_monitor/xwb_clock_monitor.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wb_crossbar/sdb_rom.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wb_crossbar/xwb_crossbar.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wb_crossbar/xwb_sdb_crossbar.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wb_onewire_master/sockit_owm.v",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wb_onewire_master/wb_onewire_master.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wb_onewire_master/xwb_onewire_master.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wb_slave_adapter/wb_slave_adapter.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wb_uart/simple_uart_pkg.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wb_uart/simple_uart_wb.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wb_uart/uart_async_rx.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wb_uart/uart_async_tx.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wb_uart/uart_baud_gen.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wb_uart/wb_simple_uart.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wb_uart/xwb_simple_uart.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wbgen2/wbgen2_eic.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wbgen2/wbgen2_fifo_sync.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wbgen2/wbgen2_pkg.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wishbone_pkg.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wb_vuart/xwb_vuart.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wb_vuart/vuart_board_map.vhd",
    "wr-cores/ip_cores/general-cores/modules/wishbone/wb_vuart/vuart_host_map.vhd",

    # uRV CPU Modules.
    "wr-cores/ip_cores/urv-core/rtl/urv_cpu.v",
    "wr-cores/ip_cores/urv-core/rtl/urv_csr.v",
    "wr-cores/ip_cores/urv-core/rtl/urv_decode.v",
    "wr-cores/ip_cores/urv-core/rtl/urv_divide.v",
    "wr-cores/ip_cores/urv-core/rtl/urv_ecc.v",
    "wr-cores/ip_cores/urv-core/rtl/urv_exceptions.v",
    "wr-cores/ip_cores/urv-core/rtl/urv_exec.v",
    "wr-cores/ip_cores/urv-core/rtl/urv_fetch.v",
    "wr-cores/ip_cores/urv-core/rtl/urv_multiply.v",
    "wr-cores/ip_cores/urv-core/rtl/urv_pkg.vhd",
    "wr-cores/ip_cores/urv-core/rtl/urv_regfile.v",
    "wr-cores/ip_cores/urv-core/rtl/urv_shifter.v",
    "wr-cores/ip_cores/urv-core/rtl/urv_timer.v",
    "wr-cores/ip_cores/urv-core/rtl/urv_writeback.v",

    # Fabric Modules.
    "wr-cores/modules/fabric/wr_fabric_pkg.vhd",
    "wr-cores/modules/fabric/xwb_fabric_sink.vhd",
    "wr-cores/modules/fabric/xwb_fabric_source.vhd",
    "wr-cores/modules/fabric/xwrf_loopback/lbk_pkg.vhd",
    "wr-cores/modules/fabric/xwrf_loopback/lbk_wishbone_controller.vhd",
    "wr-cores/modules/fabric/xwrf_loopback/xwrf_loopback.vhd",
    #"wr-cores/modules/fabric/xwrf_mux.vhd",

    # Timing Modules.
    "wr-cores/modules/timing/dmtd_phase_meas.vhd",
    "wr-cores/modules/timing/dmtd_sampler.vhd",
    "wr-cores/modules/timing/dmtd_with_deglitcher.vhd",
    "wr-cores/modules/timing/pulse_stamper.vhd",
    "wr-cores/modules/timing/pulse_stamper_sync.vhd",
    "wr-cores/modules/wr_timecodes/wr_timecode_pkg.vhd",
    "wr-cores/modules/wr_timecodes/wr_timecodes.vhd",
    "wr-cores/modules/wr_timecodes/timecode_regs.vhd",
    "wr-cores/modules/wr_timecodes/utc2bcd.vhd",
    "wr-cores/modules/wr_timecodes/hex2bcd.vhd",
    "wr-cores/modules/wr_timecodes/utc_timecode.vhd",


    # WR Endpoint Modules.
    "wr-cores/modules/wr_endpoint/endpoint_pkg.vhd",
    "wr-cores/modules/wr_endpoint/endpoint_private_pkg.vhd",
    "wr-cores/modules/wr_endpoint/ep_1000basex_pcs.vhd",
    "wr-cores/modules/wr_endpoint/ep_autonegotiation.vhd",
    "wr-cores/modules/wr_endpoint/ep_clock_alignment_fifo.vhd",
    "wr-cores/modules/wr_endpoint/ep_crc32_pkg.vhd",
    "wr-cores/modules/wr_endpoint/ep_leds_controller.vhd",
    "wr-cores/modules/wr_endpoint/ep_mdio_regs.vhd",
    "wr-cores/modules/wr_endpoint/ep_packet_filter.vhd",
    "wr-cores/modules/wr_endpoint/ep_registers_pkg.vhd",
    "wr-cores/modules/wr_endpoint/ep_rtu_header_extract.vhd",
    "wr-cores/modules/wr_endpoint/ep_rx_buffer.vhd",
    "wr-cores/modules/wr_endpoint/ep_rx_crc_size_check.vhd",
    "wr-cores/modules/wr_endpoint/ep_rx_early_address_match.vhd",
    "wr-cores/modules/wr_endpoint/ep_rx_oob_insert.vhd",
    "wr-cores/modules/wr_endpoint/ep_rx_path.vhd",
    "wr-cores/modules/wr_endpoint/ep_rx_pcs_16bit.vhd",
    "wr-cores/modules/wr_endpoint/ep_rx_pcs_8bit.vhd",
    "wr-cores/modules/wr_endpoint/ep_rx_status_reg_insert.vhd",
    "wr-cores/modules/wr_endpoint/ep_rx_vlan_unit.vhd",
    "wr-cores/modules/wr_endpoint/ep_rx_wb_master.vhd",
    "wr-cores/modules/wr_endpoint/ep_sync_detect.vhd",
    "wr-cores/modules/wr_endpoint/ep_sync_detect_16bit.vhd",
    "wr-cores/modules/wr_endpoint/ep_timestamping_unit.vhd",
    "wr-cores/modules/wr_endpoint/ep_ts_counter.vhd",
    "wr-cores/modules/wr_endpoint/ep_tx_crc_inserter.vhd",
    "wr-cores/modules/wr_endpoint/ep_tx_header_processor.vhd",
    "wr-cores/modules/wr_endpoint/ep_tx_inject_ctrl.vhd",
    "wr-cores/modules/wr_endpoint/ep_tx_packet_injection.vhd",
    "wr-cores/modules/wr_endpoint/ep_tx_path.vhd",
    "wr-cores/modules/wr_endpoint/ep_tx_pcs_16bit.vhd",
    "wr-cores/modules/wr_endpoint/ep_tx_pcs_8bit.vhd",
    "wr-cores/modules/wr_endpoint/ep_tx_vlan_unit.vhd",
    "wr-cores/modules/wr_endpoint/ep_wishbone_controller.vhd",
    "wr-cores/modules/wr_endpoint/wr_endpoint.vhd",

    # WR Mini NIC Modules.
    "wr-cores/modules/wr_endpoint/xwr_endpoint.vhd",
    "wr-cores/modules/wr_mini_nic/wr_mini_nic_map.vhd",
    "wr-cores/modules/wr_mini_nic/wr_mini_nic.vhd",
    "wr-cores/modules/wr_mini_nic/xwr_mini_nic.vhd",

    # WR PPS Modules.
    "wr-cores/modules/wr_pps_gen/pps_gen_wb.vhd",
    "wr-cores/modules/wr_pps_gen/wr_pps_gen.vhd",
    "wr-cores/modules/wr_pps_gen/xwr_pps_gen.vhd",

    # WR SoftPLL Modules.
    "wr-cores/modules/wr_softpll_ng/softpll_pkg.vhd",
    "wr-cores/modules/wr_softpll_ng/spll_aligner.vhd",
    "wr-cores/modules/wr_softpll_ng/spll_wb_slave.vhd",
    "wr-cores/modules/wr_softpll_ng/spll_wbgen2_pkg.vhd",
    "wr-cores/modules/wr_softpll_ng/spll_host_map.vhd",
    "wr-cores/modules/wr_softpll_ng/xwr_softpll_ng.vhd",

    # WR Streamers Modules.
    "wr-cores/modules/wr_streamers/dropping_buffer.vhd",
    "wr-cores/modules/wr_streamers/escape_detector.vhd",
    "wr-cores/modules/wr_streamers/escape_inserter.vhd",
    "wr-cores/modules/wr_streamers/fifo_showahead_adapter.vhd",
    "wr-cores/modules/wr_streamers/fixed_latency_delay.vhd",
    "wr-cores/modules/wr_streamers/fixed_latency_ts_match.vhd",
    "wr-cores/modules/wr_streamers/streamers_pkg.vhd",
    "wr-cores/modules/wr_streamers/streamers_priv_pkg.vhd",
    "wr-cores/modules/wr_streamers/ts_restore_tai.vhd",
    "wr-cores/modules/wr_streamers/wr_streamers_wb.vhd",
    "wr-cores/modules/wr_streamers/wr_streamers_wbgen2_pkg.vhd",
    "wr-cores/modules/wr_streamers/xrtx_streamers_stats.vhd",
    "wr-cores/modules/wr_streamers/xrx_streamer.vhd",
    "wr-cores/modules/wr_streamers/xrx_streamers_stats.vhd",
    "wr-cores/modules/wr_streamers/xtx_streamer.vhd",
    "wr-cores/modules/wr_streamers/xtx_streamers_stats.vhd",
    "wr-cores/modules/wr_streamers/xwr_streamers.vhd",
    "wr-cores/modules/wr_tbi_phy/disparity_gen_pkg.vhd",

    # WR Core Modules.
    "wr-cores/modules/wrc_core/wr_core.vhd",
    "wr-cores/modules/wrc_core/wrc_cpu_csr.vhd",
    "wr-cores/modules/wrc_core/wrc_diags_dpram.vhd",
    "wr-cores/modules/wrc_core/wrc_syscon.vhd",
    "wr-cores/modules/wrc_core/wrc_syscon_map.vhd",
    "wr-cores/modules/wrc_core/wrc_urv_wrapper.vhd",
    os.path.join(cdir, "wr-cores/modules/wrc_core/wrc_urv_external_memory.vhd"),
    os.path.join(cdir, "wr-cores/modules/wrc_core/wrc_external_cpu_control.vhd"),
    "wr-cores/modules/wrc_core/wrcore_pkg.vhd",
    "wr-cores/modules/wrc_core/xwr_core.vhd",
    "wr-cores/modules/wrc_core/xwr_subsystem.vhd",
    "wr-cores/modules/wrc_core/wrc_host_map.vhd",
    "wr-cores/modules/wrc_core/wrc_devices_map.vhd",

    # WR PHY Modules.
    # in a future version : "wr-cores/platform/xilinx/7Series/GTP-7/whiterabbit_gtpe2_channel_wrapper_gtrxreset_seq.vhd",
    "wr-cores/platform/xilinx/7Series/GTPE2/whiterabbit_gtpe2_channel_wrapper_gtrxreset_seq.vhd",
    "wr-cores/platform/xilinx/common/gtp_bitslide.vhd",
    "wr-cores/platform/xilinx/wr_xilinx_pkg.vhd",

    # WR PHY Modules for Kintex / GTX.
    # in a future version : "wr-cores/platform/xilinx/7Series/GTX-7/whiterabbit_gtxe2_channel_wrapper_gt.vhd",
    # in a future version : "wr-cores/platform/xilinx/7Series/GTX-7/wr_gtx_phy_family7.vhd",
    "wr-cores/platform/xilinx/7Series/GTXE2/whiterabbit_gtxe2_channel_wrapper_gt.vhd",
    "wr-cores/platform/xilinx/7Series/GTXE2/wr_gtx_phy_family7.vhd",
]

    # LiteX-WR NIC adapted files.
    # ----------------------------------------------------------------------------------------------
wr_core_files += [
    # WR PHY Modules.
    os.path.join(cdir, "wr-cores/platform/xilinx/wr_gtp_phy/family7-gtp/whiterabbit_gtpe2_channel_wrapper.vhd"),
    os.path.join(cdir, "wr-cores/platform/xilinx/wr_gtp_phy/family7-gtp/whiterabbit_gtpe2_channel_wrapper_gt.vhd"),
    os.path.join(cdir, "wr-cores/platform/xilinx/wr_gtp_phy/family7-gtp/wr_gtp_phy_family7.vhd"),

    # WR Fabric Modules.
    os.path.join(cdir, "wr-cores/modules/fabric/xwrf_mux.vhd"),

    # WR Platform.
    os.path.join(cdir, "wr-cores/platform/xilinx/xwrc_platform_vivado.vhd"),

    # WR Board.
    os.path.join(cdir, "wr-cores/board/litex_wr_nic/xwrc_board_litex_wr_nic.vhd"),
    os.path.join(cdir, "wr-cores/board/litex_wr_nic/xwrc_board_litex_wr_nic_wrapper.vhd"),

    # WR MMCM phase shift
    os.path.join(cdir, "wr-cores/modules/ps_gen/ps_gen.vhdl"),
]
