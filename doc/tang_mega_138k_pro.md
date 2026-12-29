# Tang Mega 138K Pro White Rabbit

![White Rabbit on the Tang Mega 138K Pro: the build-time WR CPU choice, the board clocking and the link to a WR peer](wr_tang_mega_cpu_options.png)

This target runs White Rabbit on the **GW5AST-138B of the 138K Pro dock** and
synchronizes as WR master or slave with a SPEC-A7 or Acorn peer over SFP0
(or SFP1). It reuses LiteEth's raw Gowin SerDes and LiteX 8b/10b for the
PHY, keeps the upstream WR endpoint, PCS, timestamping and uRV firmware, and
adds two clock actuators from the dock hardware:

- **Main clock**: the dock's MS5351 clock generator provides the 100 MHz
  SerDes reference. The FPGA fine-tunes its PLL feedback fraction over I2C,
  which shifts the reference, the 125 MHz transmit clock and the WR reference
  time together.
- **Helper clock**: the GW5A PLL dynamic phase adjustment steps the 62.5 MHz
  DDMTD clock. A steady step rate is a frequency offset of up to ±195 ppm.

By default the WR CPU is the uRV, running from a single-cycle LiteX RAM
inside the core. This matters: through the SoC bus the SoftPLL interrupt took
about half of the CPU and the slave servo lost lock every minute or so.
`--wr-cpu-type` runs the same firmware on a LiteX VexRiscv or on the device's
hardened AE350 instead; see [WR CPU](#wr-cpu).

The gateware also reads the SFP module EEPROM and serves it to the firmware,
outputs the WR PPS and timestamps an external PPS against the WR time.

USB is required for programming and debug; there is no PCIe NIC,
external-reference input or persistent storage.

## Build

Use Gowin **1.9.12** with GW5AST-138B support, **GHDL 6.0.0** with synthesis
support, and the project's RISC-V 11.2 toolchain. Put `ghdl` and `gw_sh` on
`PATH`. Older GHDL development snapshots can crash during WR conversion;
[GHDL release binaries](https://github.com/ghdl/ghdl/releases/tag/v6.0.0)
include an Ubuntu 24.04 build. GHDL converts the portable WR VHDL to Verilog;
Gowin synthesizes and routes it together with the LiteX logic and uRV RTL.

Install these Python source revisions in an isolated environment. The older
Acorn/SPEC dependency manifest predates the required Gowin support.

| Repository | Revision |
| --- | --- |
| `m-labs/migen` | `4c2ae8dfeea37f235b52acb8166f12acaaae4f7c` |
| `enjoy-digital/litex` | `0e57a19e9180470aa1a06080a568ef6edda47db1` (`GW5APLL.expose_dpa`, [#2628](https://github.com/enjoy-digital/litex/pull/2628)) |
| `litex-hub/litex-boards` | `58634aac7029fd80dc7a8bbff1e5fbe22e141fb2` |
| `enjoy-digital/liteeth` | `77bccd4a4ea18eaee21c7686dc5ad8acec8b65d5` plus [PR #229](https://github.com/enjoy-digital/liteeth/pull/229) (SerDes FIFO levels) |
| `enjoy-digital/litescope` | `6bf3b92f261c50b8c7c74947f84e692ae846f512` |

From the repository root:

```sh
python3 tang_mega_138k_pro_wr.py --build
```

This builds the pinned upstream WRPC firmware with its **8-bit PHY** profile
and read-only storage overlay. Its `tang_mega_138k_pro_wrc.*` filenames are
separate from the Acorn/SPEC 16-bit images, and each WR CPU has its own
image; see [WR CPU](#wr-cpu). The firmware binary initializes the 128 KiB CPU
RAM, which the host also reaches at `wr_cpu_ram` (`0x10000000`) for reloading
without a rebuild. The WR HDL revision and submodules are checked by the
normal core builder.

The output directory contains `gateware/sipeed_tang_mega_138k_pro.fs` and
`csr.csv`. Keep them together. Use `--sfp 1` for SFP-1, with a separate
`--output-dir`. Only one SFP lane is instantiated per build.
The firmware build also leaves its `wrc.elf` there, whose symbols host
tools use to reach firmware data.

The dock has no calibration storage, so the WR link delays start at 0 unless
`--wr-delays TX_PS RX_PS` builds them into the firmware as the defaults of
`sfp_info` (a module matched in an SFP database would still replace them).
The value depends on the two board designs and their links: against the
LiteX Acorn Baseboard Mini (CLE-215+), `--wr-delays 384000 0` aligned the two
PPS to within the Acorn's 16 ns sampling for two Acorns, on SFP0 and SFP1,
with two DAC cables (see [PPS](#pps)). It requires the firmware build, so it cannot be
combined with `--skip-firmware-build`.
`--skip-firmware-build` reuses the Tang firmware already built in this
checkout, `--with-analyzer` adds a LiteScope capture of the raw and decoded
RX symbols on the recovered clock (see below). Retain generated reports and
captures under `build/`, outside commits.

The build runs with zero setup/hold violations on Gowin 1.9.12 and uses about
9% of the logic and 26% of the block RAM of the GW5AST-138. Portable source
overlays keep the vendor-specific changes out of the shared WR checkout: the
packet-filter ALU, the PPS pulse-width counter and the replication of the
reset synchronizers' second stage are what let the 125 MHz receive path and
the WR reference path close on this device.

## Dock clock generator

The tuner assumes the documented dock configuration of MS5351 PLL0
(`pll_switch 0`): PLLA at 25 MHz × 36 = 900 MHz and MS0/MS1 = /9 for the
100 MHz differential reference on Q1 REFCLK1, i.e. the 100 MHz line of the
[Sipeed clock setup guide](https://github.com/sipeed/TangMega-138KPro-example/blob/main/sfp%2B/docs/SET_5351.md).
The FPGA only rewrites PLLA's P1/P2/P3 registers: bit 20 of its 21-bit code
selects ×36 or ×35 127/128 and the low bits are the fraction with a 2**20 - 1
denominator, so the tuning range is ±1/(128 × 36) = ±217 ppm in steps of
about 0.2 ppb. No PLL reset is needed for these updates and the SerDes stays
locked through them. Every 256th update rewrites all eight registers.

The dock's debugger MCU programs the MS5351 at power-up from its saved
configuration; it does not touch the chip afterwards, and the FPGA never
changes the integer multiplier or the output dividers. If a previous session
left the chip in another state, check or restore it through the target's
host I2C path. The tool drives the FPGA UART directly (stop `litex_server`
first): the MS5351 aborts transfers whose clock edges are milliseconds apart,
so the bit-bang states are sent as fixed-address UARTBone bursts.

```sh
python3 tools/tang_ms5351.py --csr-csv build/tang_mega_138k_pro_wr/csr.csv --uart-port /dev/serial/by-id/FPGA_UART
python3 tools/tang_ms5351.py --csr-csv build/tang_mega_138k_pro_wr/csr.csv --uart-port /dev/serial/by-id/FPGA_UART --restore
```

`--restore` programs ×36 and /9, routes MS0 to CLK0 and its inverted copy to
CLK1 from the tuned PLL, resets that PLL and re-enables the outputs; the SerDes
reference is interrupted for a few milliseconds. The check also decodes the
CLK0/CLK1 control registers, so it reports which PLL actually clocks the
reference.

### PLL A or PLL B

The PLL that clocks MS0 is selected by CLK0's control register (16). On one
bench dock, Sipeed's debugger `pll P0:36 D0@P0:9 …` command wrote PLLA but
set CLK0 to `0x6c` (MS0 from PLLB, integer mode) while PLLB stayed
unprogrammed. The SerDes then ran from an undefined reference (its TX clock
measured about 49 MHz instead of 125 MHz) while still reporting PLL and CDR
lock and intermittent comma alignment; the WR and LiteEth links stayed down.
Programming PLLB as well (`pll P0:36 P1:36 D0@P1:9 D1@P1:9 O0@D0:0,0
O1@D0:0,1`) brought the link up. The console's own state still reported the
dividers on P0, so a power cycle may restore the unprogrammed PLLB.

The gateware can tune either PLL. With MS0 clocked by PLLB, build with
`--main-pll B`: the tuner then writes PLLB's registers from start-up, which
also reprograms it after such a power cycle. On this bench a dock power
cycle did bring CLK0 back on PLLA; `tools/tang_ms5351.py --pll B --restore`
then restored the routing and the SFP1 link relocked with `crtt` within
0.1 ns of its value before the power cycle. Check with the same PLL:

```sh
python3 tang_mega_138k_pro_wr.py --build --main-pll B --main-center CENTER
python3 tools/tang_ms5351.py --csr-csv build/tang_mega_138k_pro_wr/csr.csv --uart-port /dev/serial/by-id/FPGA_UART --pll B
```

`tang_mega_138k_pro_liteeth_nic.py` checks the physical layer without WR: it
uses the same lane and reference with LiteEth's 1000BASE-X PCS, and measures
the SerDes TX/RX clocks against the 50 MHz oscillator
(`tx_clk_freq_value`, `rx_clk_freq_value`, in Hz). A wrong reference shows
directly there. Against an
Acorn peer, this dock ran 79.7 ppm above the peer at the nominal ×36,
which sets the WR centre: `2**20 - 79.7e-6 / (217e-6 / 2**20)` ≈ 663600.
Without it, the default centre leaves the Tang about 80 ppm off before lock:
the Acorn's link then drops every few seconds and its console prints `Wrong
SFP checksum` at each link-up, which looks like a lane or module fault. Build
with `--main-center 663602` on this bench, or write `main_tuning_center`
after loading. The FPGA reaches
the chip through the dock's 8-way I2C multiplexer (channel 3); the same host
path with `main_i2c_sel` selects the SFP0/SFP1 EEPROMs on channels 0/1.

## PCIe NIC

`tang_mega_138k_pro_liteeth_nic.py --with-pcie` builds a LitePCIe/LiteEth NIC:
the dock's PCIe x4 edge (Gowin hard controller, LitePCIe `GW5APCIEPHY`, 64-bit
core datapath, MSI) carries LiteEth MACs to the host, through the NIC driver in
`litex_wr_nic/software/litex_nic`, as on the Acorn. `--eth-ports` lists the
connectors, one NIC interface each in this order: `sfp0` and/or `sfp1` (see
below), then `rj45` (RGMII PHY, 25 MHz reference from the FPGA on `ephy_clk`).
`--sfp-phy` sets the SFP line standard (`1000basex` by default, `2500basex`,
`5gbaser` or `10gbaser`).
It has no White Rabbit and no PTM (the Gowin IP has none). UARTBone stays on the
debugger UART for host-less checks; LED 0 shows the PCIe link.

```sh
python3 tang_mega_138k_pro_liteeth_nic.py --build --with-pcie --eth-ports sfp0,sfp1 --with-spi-flash \
    --pcie-serdes-csr <x4.csr> --output-dir build/tang-pcie-nic
```

- Needs LiteEth with the link-down reset of the PHYs (`link_down_reset_time`) and
  LitePCIe with the TX byte enables, the straddled RX TLPs and the MSI request fix
  of the GW5A PHY: without them the hard IP sends malformed completions, RX TLPs
  get lost and interrupts stop. Recommended: LiteX's `ClockDomainCrossing(with_common_rst=True)`
  reset fix (not upstream yet). Without it the build works, but old words are sent again after a reset (see
  "PCIe resets").
- The GW5 SerDes needs a configuration (`.csr`) for the PCIe quad (Q0, reference
  clock Q0 REFCLK0 from the slot), and the LitePCIe IP does not provide one yet.
  `--pcie-serdes-csr` loads one with `set_csr`;
  its trailer sets the class (`0xb000cc`) and BAR0 size
  (`0xb00048`, 1 MB). Without it Gowin stops with `CM2031`. The x4 `.csr` of
  PCIe-Lab-on-Chip (Gowin template plus this trailer) was used here.
- The PLL outputs are declared on the PLL pins, the 125 MHz PCIe clock as
  `pcie_clk`, which LitePCIe's false paths name; `serdesRetiming` is enabled.
- The script sets the PCI ID of the NIC (`22c2:e021`, see
  [Linux drivers](nic_driver.md)) in this configuration; the class is 05/80
  unless the `.csr` changes it to 02/00.
- In a slot, JTAG does not work (A5-A8): build with `--with-spi-flash` and
  update the flash through the design (see "Updating in a slot").
- The driver is the same as on the other boards and needs no rebuild for an
  image: it reads the register addresses in the gateware
  ([driver table](nic_driver.md#driver-table)).
- Timing at the default 75 MHz system clock is placement-dependent with
  Gowin 1.9.12: try `--place-option` 0-4 (and `--route-option`) when a
  build misses it. `--build` fails when the timing report has setup, hold, recovery or
  removal violations, or lacks one of these tables or a constrained clock (Gowin itself does not fail),
  and renames the bitstreams to `*.timing_not_met`;
  `--allow-timing-violations` skips the check.
  Do not flash such an image: it can lose PCIe and UARTBone, and in a slot nothing
  else can rewrite the flash (JTAG only works with the host powered off).
- `--eth-rx-slots` sets the receive slots per port (default 4). Frames received
  while all slots are full are dropped and counted in `ethmacN_sram_writer_errors`.

Tested (with the first version of this NIC) in a PC x16 slot (Linux 6.8, 5 GT/s x4 after retraining the root port):
on the RJ45 port, with the PHY in loopback, 375000 frames compared byte for byte
with 0 errors (about 470 Mbit/s), no AER errors and no TX timeouts.

### SFP NIC

`--with-pcie --eth-ports sfpN` puts the MAC on SFP N (Q1 lane N,
LiteEth `GW5_1000BASEX`, 100 MHz Q1 REFCLK1) next to the PCIe x4 on Q0:

- Gowin PnR only accepts a GW5 quad in the same Verilog module as the
  `GTR12_UPAR`/`GTR12_PMAC` the PCIe IP uses (otherwise `PA2056` on every quad
  pin). `GW5APCIEPHYQ1` (`litex_wr_nic/gateware/gw5_pcie_serdes.py`) therefore
  regenerates the SerDes wrapper with `GowinModGen` (PCIe on Q0 plus a
  Customized PHY on Q1 lane N, as the Gowin IDE does), supplies the Customized
  PHY module as plain wiring, and connects the LiteEth lane to its ports; the
  LiteEth quad instance is dropped.
- Gowin takes one SerDes configuration for all quads. The script writes the
  1000BASE-X lane configuration first, then the PCIe `.csr` without its Q1 writes
  (`combine_serdes_csr`). With the PCIe writes first and the lane writes after
  them, the receiver CDR never locked.
- The PHY resets itself when the link stays down 2 s (`ethphy_link_resets`
  counts these resets): after the host loads the driver, the lane sometimes
  stays locked but not aligned until a PHY reset.
- LEDs 1-3 show the SFP status (CDR lock, comma alignment, link up).
- `--eth-ports sfp0,sfp1` gives one NIC interface per cage (two MACs and DMAs, PHYs
  `ethphy0`/`ethphy1`, CSRs `sfp0_*`/`sfp1_*`, LEDs 1/2 = SFP0/SFP1 link). LiteEth
  configures one lane at a time (the other lane disabled), so the two lanes use a
  configuration generated with Gowin's generator from LiteEth's TOML with both
  lanes enabled (`litex_wr_nic/gateware/gw5_q1_dual_config.py`, which gives the
  command); each lane's registers end as in LiteEth's configuration for that lane.
  The CSR space grows to 64 locations for the extra cores. Tested against the
  Acorn's two SFP ports: both links up, 30000 frames each way on each port with
  0 errors, both ports at once with 0 errors, and with the Acorn's SFP1 PHY held
  in reset only SFP1 went down, reset itself every 2 s and relinked.
- `rj45` after the SFP ports adds the RJ45 port as one more NIC interface
  (`--eth-ports sfp0,sfp1,rj45`: three MACs and DMAs, PHYs `ethphy0`-`ethphy2`,
  the RJ45 PHY's receive clock in `rj45_rx_clk_freq`). Timing is
  tight: try the placement options.
- The RJ45 port works at 10, 100 or 1000 Mb/s, full duplex only. The gateware
  follows the speed that the PHY negotiated and reports between the frames
  (RGMII in-band status, `ethphyN_rx_inband_status`: bit 0 link, bits 1-2 speed
  (0: 10, 1: 100, 2: 1000 Mb/s), bit 3 full duplex); a PHY that reports no link
  leaves it at the last speed, 1000 Mb/s after a reset. Linux shows the
  link and its speed ([link state](nic_driver.md#link-state)). Tested on hardware
  with a USB adapter (AX88179), `--eth-ports rj45`, TCP sent/received: 941/897,
  94.0/94.1 and 9.4/9.2 Mb/s, copies identical each way, both directions at
  once, 19 random speed changes, interface down/up under traffic at 10 Mb/s.

- `--sfp-phy 2500basex` (with `--eth-ports sfp0,sfp1`) runs both cages at 2500BASE-X
  (`litex_wr_nic/gateware/gw5_2500basex.py`). The lanes run at 3.125 Gb/s in raw
  20-bit mode with the 1:2 gearbox (four code-groups per 78.125 MHz clock), with
  8b/10b in fabric and LiteEth's 32-bit PCS (`basex32.py`, shared with the
  Acorn); a one-code-group PCS would need 312.5 MHz. The RX words are rotated so ordered sets start at byte 0, as that PCS
  expects. The SerDes configuration (`gw5_q1_2500_config.py`) comes from Gowin's
  generator. Timing met with `--place-option 3` (lane clocks 85.8 to 97.6 MHz).
- `--sfp-phy 10gbaser` (with `--eth-ports sfp0,sfp1`) runs both cages at
  10GBASE-R, `5gbaser` at 5GBASE-R: see "10GBASE-R" below.

Measured with SFP0 connected to SFP1 (DAC cable), one network namespace per port, `litex_nic`, Linux 6.8, PCIe 8 GT/s
x4, 16 slots per direction and `--with-events`: TCP 941 Mb/s one way, 898 Mb/s each way at the same time (60 s, no CRC
error, 9 of 21 million frames dropped because the RX ring was full), UDP without loss at 900 Mb/s, 1 GB identical each
way, interface down/up under traffic. Timing met with `--place-option 2`, with little margin (sys at 75.01 MHz). The
SFP ports gave the same results with `--eth-ports sfp0,sfp1,rj45` (`--place-option 3`, sys at 75.07 MHz).

With both SFP ports at 10GBASE-R and the RJ45 port (`--eth-ports sfp0,sfp1,rj45 --sfp-phy 10gbaser`), only
`--place-option 2` met timing (1 and 3 failed). SFP0 to SFP1: TCP 2.9 Gb/s one way, 1.4 Gb/s each way at the same
time; RJ45 as above at 10, 100 and 1000 Mb/s. All three ports at once: copies over the RJ45 port identical at each
speed, no CRC error, about 5000 frames dropped on the SFP ports in 50 s because the RX ring was full.

At 2500BASE-X, same setup: TCP 2.35 Gb/s one way, 1.42 Gb/s each way at the same time (60 s, no CRC error; 0.4 % of the
frames dropped because the RX ring was full), UDP without loss at 900 Mb/s, 1 GB identical each way. An earlier
revision was also linked with the Acorn at 2500BASE-X: both links up, no CRC error.

### SFP modules

`--with-sfp-i2c` gives the host access to the modules of the SFP cages (only to them: the clock generators on the
other channels of the dock's multiplexer can't be selected). `tools/sfp_i2c.py` shows their vendor, part and type,
read here from a DAC (MikroTik S+DA001) and a copper module (10Gtek ASF-GE-T):

```sh
sudo python3 tools/sfp_i2c.py --csr-csv csr.csv --sfp 1               # Vendor, part, type.
sudo python3 tools/sfp_i2c.py --csr-csv csr.csv --sfp 1 --phy 2 3 27  # Registers of a copper module's PHY.
```

Many copper modules are set to 1000BASE-X and only do 1000 Mb/s. If their PHY is a Marvell 88E1111 (registers 2 and 3:
`0x0141`, `0x0cc2`) that answers over I2C, it can be set to SGMII, which `--sfp-phy 1000basex` detects, for 10, 100 and
1000 Mb/s. The module forgets it when it loses its power:

```sh
W="sudo python3 tools/sfp_i2c.py --csr-csv csr.csv --sfp 1 --phy-write"
$W 27 0x9084 # SGMII to the board (0x9088: 1000BASE-X).
$W 0 0x9140  # Reset, to apply it. It also clears register 4.
$W 4 0x0141  # 10 and 100 Mb/s full duplex (register 9 already has 1000 Mb/s).
$W 0 0x1340  # Restart the autonegotiation.
```

Tested with the ASF-GE-T on SFP1 and a USB adapter (AX88179), TCP sent/received: 94.1/94.1 Mb/s at 100 Mb/s and
9.38/9.26 Mb/s at 10 Mb/s through a D-Link 10/100 switch, 941/897 Mb/s at 1000 Mb/s with a direct cable; no CRC error.

### PCIe resets

PERST# resets the PCIe controller and the `pcie` clock domain, not the rest of the NIC: sys is only
reset by the loss of its PLL's lock. A driver reload resets nothing in the FPGA on this board: the
CRG has no reset input, so `ctrl_reset` has no effect, and only the driver stops the DMAs.

- LiteX's `ClockDomainCrossing` with a common reset sent the last words of its (empty) FIFO again after a
  reset. In simulation of these images' crossings, a PERST# did it every time for received TLPs and about
  one time in two for MSIs, and never with the LiteX fix. Without the fix the build works, with this bug.
- During PERST# the crossings to the controller accept the words of the core and lose them. With
  LiteX's `with_rst_gating`, which stalls the core instead, the simulation showed TLPs queued before
  the reset sent to the host after it, the first one without its header.
- The `10gbaser`/`5gbaser` images also drop the end of a TLP cut by a short PERST#
  (`gw5_pcie_pipelining.py`); LitePCIe's datapath, in the other images, sends it.

**Stop the interfaces before a warm reboot** (interfaces down, or driver unloaded). A PERST# with TX traffic
running is expected to stop TX on both ports until the FPGA is reloaded:

- PERST# loses the Completions of the reads in flight, and the DMA readers in sys wait for them forever.
  In simulation of the `10gbaser`/`5gbaser` images, `ethmacN_sram_reader_level` stayed at 12 to 16 of 16 slots on
  both ports after every PERST# under saturated TX traffic. `ctrl_reset`, or `pcie_dmaN_reader_enable` off and on,
  did not help. An older 10GBASE-R image with LitePCIe's datapaths did the same 23 times out of 24.
- The CSRs, the flash and `reload_reconfig` still worked over PCIe in that state, UARTBone too: reload the FPGA over
  either one (see "Updating in a slot"), no JTAG needed. The first CSR write after such a PERST# can be lost:
  write again if it had no effect.
- With the interfaces stopped first and the TX slots empty, the simulated PERST# all recovered: no old TLP, traffic and MSIs
  back.
- `litex_nic` stops the interfaces when the host shuts down.

Tested on hardware (10GBASE-R, interfaces up without traffic): after a warm
reboot, the FPGA had kept running, the NIC enumerated, no AER error, pings and TCP worked again. A PERST# under
traffic was not tested: expect TX to stop, then reload the FPGA.

### 10GBASE-R

`--sfp-phy 10gbaser` (with `--with-pcie --eth-ports sfp0,sfp1`, `rj45` optional)
uses LiteEth's `GW5_10G_BASER` on both Q1 lanes next to PCIe
(`litex_wr_nic/gateware/gw5_10gbaser.py`): 64b/66b PCS and gearboxes in fabric,
64 bits per clock at 161.13 MHz. `5gbaser` is the same datapath at half the rate
(80.57 MHz), to link with the Acorn's `5gbaser`. **Status: both work on hardware on both
cages next to PCIe, 5GBASE-R also linked with the Acorn, with an earlier
revision (see "SFP1's receiver at 5GBASE-R" below).**

```sh
python3 tang_mega_138k_pro_liteeth_nic.py --build --with-pcie --eth-ports sfp0,sfp1 --sfp-phy 10gbaser \
    --with-spi-flash --pcie-serdes-csr <x4.csr> --output-dir build/tang-nic-10g
```

- Toolchain: Gowin 1.9.12.02 SP2 (the version of the images tested on this board) or
  1.9.12.04 (the one LiteEth documents for its 10GBASE-R PHY). Both give the same
  timing and the same SerDes writes in the bitstream. The target sets `place_option 3`,
  1.9.12.04's default but not 1.9.12.02's.
- Timing: met with both cages, 16 RX and 16 TX slots, the NIC events and the SPI flash, sys at 75 MHz.
  Frequencies reached (worst of both ports for the lane clocks), with Gowin 1.9.12.02 SP2:

  | Build | sys (75 MHz) | pcie (125 MHz) | lane TX | lane RX |
  | --- | --- | --- | --- | --- |
  | `10gbaser`, `--place-option 3` | 78.6 MHz | 131.2 MHz | 169.2 MHz | 168.3 MHz |
  | `5gbaser`, `--place-option 2` | 79.9 MHz | 133.6 MHz | 165.6 MHz | 154.9 MHz |

- Gowin's place and route stops as soon as the constraints are met, so `--timing-margin`
  constrains the clocks a few % faster than they run (default: 4 for `10gbaser`, 6 for
  `5gbaser`). `--build` prints the frequency reached by each clock and fails when one is
  under its real frequency. Placement still moves it by a few % from one netlist to another.
- What makes it fit, all in `litex_wr_nic/gateware`: `gw5_pcie_pipelining.py` (LitePCIe's PHY
  datapaths, read requests and Completions), `mac_pipelining.py` and `mac_crc.py` (MAC
  CDCs, packet FIFOs and CRCs), `baser_pipelining.py` (PCS, gearboxes, XGMII adapters, PRBS
  checkers) and `wb_register.py` (registers between the Wishbone bus and the CSRs/SPI flash, one
  copy of the CSR bus per bank).
- Reference clock: 125 MHz on Q1 REFCLK0, from the dock's **second** MS5351 (PLL1),
  not the 100 MHz REFCLK1 of the other line standards (PLL0): the lane PLL cannot
  make 10.3125 or 5.15625 Gb/s from 100 MHz. PLL1 may have no saved configuration: on
  one bench dock the lanes then ran from an undefined reference (`sfpN_tx_clk_freq_value`
  at 128.7 MHz), with block lock but the link going up and down. In the design,
  `sfpN_tx_clk_freq_value` is the reference x 165/128: 161132812 Hz at 10GBASE-R (half
  at 5GBASE-R) for 125 MHz. Check it before anything else.
- To set 125 MHz, on the debugger's console (dock UART: Ctrl+X, Ctrl+C, Enter), program
  both PLLs of the chip, as the outputs are clocked by PLL B (see "PLL A or PLL B"; with
  P0 alone, as in Sipeed's guide, the reference was wrong):

  ```
  pll_switch 1
  pll P0:30 P1:30 D0@P1:6 D1@P1:6 O0@D0:0,0 O1@D0:0,1
  pll_switch 0
  choose uart
  ```

  `choose uart` gives the UART back to the FPGA (UARTBone does not answer before). The
  setting is lost at the next power cycle of the dock, unless saved with `pll_clk -s`
  while PLL1 is selected (not tested). `pll_init` programs both chips again from their
  saved configuration, whatever its arguments.
- SerDes configuration: `gw5_q1_10g_config.py`, from Gowin's generator with both
  lanes enabled, with the CDR VCO bias of Gowin's 10G IP (LiteEth found that the
  generated one does not lock) and without its one new write to Q0 (the PCIe
  quad). PCIe so gets the same register writes as in the 1000BASE-X and
  2500BASE-X images; tests check it. At 5GBASE-R, the CDR bias is the generator's, the signal detect
  threshold the one of the 10G IP (see "SFP1's receiver at 5GBASE-R" below).
- The MAC's 64-bit preamble/CRC/padding stages run in sys, only the packet FIFOs
  and CDCs at 161.13 MHz. At 75 MHz, sys carries 4.8 Gb/s per direction and port,
  so a port cannot sustain more (a full 5GBASE-R line needs 80 MHz). TX frames are stored whole before they leave at
  line rate.
- Received frames can be lost in two places, always whole. A 16 KB buffer per port
  absorbs the difference between the line and sys rates (about 10 full-size frames of a
  line rate burst); its losses are in `ethmacN_rx_datapath_drops`. Behind it, the NIC
  has 4 receive slots per port by default and does not stall the MAC (use `--eth-rx-slots 16
  --eth-tx-slots 16`): when the host does not empty them in time, the losses are in `ethmacN_sram_writer_errors`. Read both, and
  `ethmacN_rx_datapath_crc_errors` for the link itself.
- CSRs: `ethphyN_status` (`block_lock`, `high_ber`, `link_up`), `ethphyN_serdes_status`
  (`pll_lock`, `cdr_lock`), `ethphyN_link_resets` (PHY resets after 2 s without a
  link), `main_sfpN_link_up_events`/`main_sfpN_link_down_events`. LEDs 1/2 = SFP0/SFP1 link.
  `link_up` also falls when the recovered clock stops, if the CDR lock goes with it
  (`sfpN_rx_clk_freq_value` shows whether that clock runs).
- Measured with SFP0 connected to SFP1 (DAC cable), 16 slots per direction and `--with-events`, one network namespace
  per port, `litex_nic`, Linux 6.8, PCIe 8 GT/s x4:

  | | `10gbaser` | `5gbaser` |
  | --- | --- | --- |
  | TCP, one way | 2.92 Gb/s | 2.90 Gb/s |
  | TCP, both ways at once (60 s) | 1.43 Gb/s each | 1.43 Gb/s each |
  | UDP at 2.5 Gb/s | no frame lost by the NIC, 0 to 0.03 % in iperf3's socket buffer | 0.005 % lost |
  | CRC errors, link drops | 0 | 0 |
  | Frames dropped, RX ring full | 1 to 27 of 36 million | 1605 of 36 million |

  1 GB was identical each way, and the ports worked after 10 interface down/up under traffic. The line is not the limit of
  these TCP rates: they are the same at both speeds.
- SFP1's receiver at 10GBASE-R: with the generator's automatic equaliser (CTLE), SFP1 had 6 to 11 frames with a
  CRC error per million, SFP0 none. `gw5_q1_10g_config.py` sets it by hand, to boost 9 and attenuation 4, with a
  signal detect threshold of 2. Damaged frames on SFP1 with 64 to 1518-byte frames at line rate from SFP0 over a
  DAC, settings written at run time:

  | Boost / attenuation | Damaged frames per minute (91 million frames) |
  | --- | --- |
  | 9 / 2 | 5.5 |
  | 9 / 3 to 9 / 6 | 0 to 0.5 (9 / 4: 5 in 30 minutes, about 3 bit errors in 10^13) |
  | 9 / 7 | 1.4 to 2.2 |
  | 9 / 8 | 5 |
  | 8 / 4, 10 / 4 | 44, 18000 |

  PRBS31 does not show them (no error in 17 minutes with 9 / 7): use real frames to tune a receiver. SFP0's TX
  cursors (`0x908238`: `0x0b00`) are one step from a value SFP1 does not receive well (`0x0c00`: 830 per minute).
  Found on one board with one cable: check `ethmacN_rx_datapath_crc_errors` on another one. 5GBASE-R keeps the
  automatic mode.
- SFP1's receiver at 5GBASE-R: with the generator's signal detect threshold (6), SFP1 lost its block lock for about
  10 us, 8 to 21 times per 90 s (3 to 5 full-size frames each time, no bad CRC), with or without traffic; SFP0 did not. PRBS31
  showed no error: most likely, the long runs of equal bits of real traffic (31 at most in PRBS31) were
  taken for a lost signal. Measured with 45 s per value: no loss with 0 to 5, 7 or 8 losses with 6, no usable link with 7.
  `gw5_q1_10g_config.py` sets 3 on both lanes, as Gowin's 10G IP. With it, and an earlier revision of both images,
  both ports linked with the Acorn at the line rate both ways at once: 5.5 billion frames of 64 to 1518 bytes in 30 min, none lost or damaged, no loss of
  the link; same (25 s each) after 8 reloads of the FPGA. A lost signal is still detected, and the link is back
  about 1 ms after the signal. Found on one board.
- Gowin's generator also writes the RX couple mode of lane 1 (`cfg_rx_couple_mode`) in lane 2's register
  (`0x9084dc`), so lane 1's (`0x9083dc`) kept its reset value. `gw5_q1_10g_config.py` writes it too; it did not
  change the error rate.
- The lanes' SerDes registers can be read and written at run time (`serdes_drp_*` CSRs,
  `gw5_drp.py`), through the PCIe controller's DRP port, to tune a receiver without a build. Only the
  Q1 quad can be reached (the top digit of the address is fixed). See "Tuning an SFP receiver".
- `--with-prbs` adds LiteEth's PRBS31 generator and checker to the PHYs: enable
  `tx_prbs31_enable`/`rx_prbs31_enable` in `ethphyN_control`, read `ethphyN_rx_prbs_errors`
  (3 counts per isolated bit error). There is no link during the pattern: the reset after 2 s without a link is held
  off while `rx_prbs31_enable` is set.
- Media: SFP+ DAC cables or 10G SFP+ modules (5GBASE-R: DAC cables or CDR-less
  modules).

### Tuning an SFP receiver

`tools/tang_serdes.py` reads and writes the SerDes registers of an image with the `serdes_drp`
CSRs, over UARTBone or (`--pcie`) over PCIe on the host. The writes are lost when the FPGA is
configured again: put a good setting in `gw5_q1_10g_config.py`.

```sh
python3 tools/tang_serdes.py --csr-csv <image>/csr.csv lanes                    # compare lanes 0 and 1
python3 tools/tang_serdes.py --csr-csv <image>/csr.csv write 0x9083dc 0x31      # write, read back
```

Registers of lane 1 (SFP1), from Gowin's configurations and generator output, not from a register
documentation. Lane 0's are 0x100 lower for `0x9083xx` and 0x200 lower for `0x9004xx`/`0x9005xx`:

| Register | Setting | Values |
| --- | --- | --- |
| `0x9083dc` | RX couple mode | `0x31` (lane 0's); reset value: read `0x9085dc`, lane 3's, never written |
| `0x9083d0` | CTLE boost, manual | `0x000BBBB1`, B from 0 to 15 (generator: 9) |
| `0x9083d4` | CTLE attenuation, manual | `0x000AAAA1`, A from 0 to 15 (generator: 7, used on SFP1 at 10GBASE-R: 4) |
| `0x9005a7`, `0x9005a2` | CTLE mode | manual: `0x60000000` then `0x00010000`; automatic: both 0 |
| `0x90045c` | signal detect threshold [7:5], CDR VCO bias [4:1] | `0x5D`: 2 and 14 (10G, `0x7D` on SFP0); `0x71`: 3 and 8 (5G; generator: `0xD1`, 6 and 8) |
| `0x90053e` | CDR restart | `0x00010000` then 0, after a change |

The far end's transmitter counts too: over a SFP0-SFP1 cable, `0x908234` (level) and `0x908238`
(cursors) of lane 0 feed SFP1.

### Updating in a slot

In a slot, JTAG does not work (and JTAG-SPI flash writes corrupt the flash), so
new images go to the SPI flash through the running design
(`--with-spi-flash`): over PCIe from the host, or over UARTBone.

```sh
# Over PCIe, on the host (root; BAR0 through sysfs, the NIC driver can stay loaded):
python3 tools/tang_flash.py --pcie 0000:01:00.0 --csr-csv <running image>/csr.csv \
    --bin <new image>/gateware/impl/pnr/project.bin
# Over UARTBone:
litex_server --uart --uart-port /dev/ttyUSBx --uart-baudrate 115200
python3 tools/tang_flash.py --csr-csv <running image>/csr.csv \
    --bin <new image>/gateware/impl/pnr/project.bin
```

Over PCIe, BAR0 maps the CSRs only, so the tool programs pages with LiteSPI's
master CSRs (the SPI clock, 7.5 MHz, sets the pace): erase, program and verify
of a 4.8 MB image take about 30 s, against about 15 min over UARTBone (which
programs through the memory-mapped flash window). BAR0 accesses must be 32-bit:
a byte access to a FIFO register such as `master_rxtx` acts as a whole access.

`--with-spi-flash` also adds `FPGAReload`: writing `0xac` to `reload_reconfig`
pulls RECONFIG_N (AE16, where Gowin only allows an output buffer) low for 1 ms,
1 s after the write, and the FPGA reloads from the flash. With `--reload` the
tool starts the new image without the SoM RESET key:

- over PCIe, unload the driver first: the tool writes `reload_reconfig`,
  removes the device within the delay (so the link drop is not a surprise to
  the host), then rescans the bus;
- over UARTBone, unload the driver and remove the device first, and rescan once
  the new image runs.

The flash has a single image. The tool refuses a file that is not a complete
bitstream for this FPGA, or a flash that does not answer with its ID, and Ctrl+C or
a lost terminal do not stop the write. If it says that the flash has no valid boot
image, do not power cycle the board: run the same command again, the running
design still works.

After the rescan the link can come back at 2.5 GT/s, which limits the throughput: check `LnkSta` in `lspci -vv` and
retrain the root port for its full speed (`setpci -s <root port> CAP_EXP+0x10.w=0x0020:0x0020`).

Tested in the slot (Linux 6.8): `--pcie --reload` wrote, verified and started a
4.8 MB image in 35 s (erase 8 s, program 18 s, verify 5 s), and both SFP ports carried
traffic again with 0 errors. Writing over PCIe with the driver loaded and
traffic running also worked. With a link at 8 GT/s, the root port logs AER errors
(receiver errors, malformed TLPs) while the FPGA is loaded, with the device already
removed from the host, and none after the rescan.

RECONFIG_N must not be driven from a register: one whose power-up value pulls
the pin low reloads the FPGA at every wake-up, in a loop that also blocks PCIe,
UARTBone and JTAG in the slot (JTAG works again with the host powered off).

## SFP module identification

WRPC bit-bangs the module EEPROM (SFF-8472 A0h) from its own GPIO, but on
this dock that EEPROM shares the I2C bus with the clock generator, and the
firmware's transfers cannot be stalled while the servo is updating the
clock. The gateware therefore reads the EEPROM into a memory with a hardware
I2C master between clock updates and serves that copy to the firmware as a
24Cxx-style device, so `sfp match` and `sfp info` work while the servo runs.

The reader takes the bus between clock updates, selects the module's
multiplexer channel (0 for SFP0, 1 for SFP1), reads all 256 bytes and
releases the bus; it retries every second until a copy is acknowledged, so a
module inserted later is picked up. The firmware runs `sfp match` at
start-up. Its CSRs report the state:

| Register | Meaning |
| --- | --- |
| `sfp_eeprom_reader_status` | A valid copy is held; a read is in progress |
| `sfp_eeprom_reader_reads`, `sfp_eeprom_reader_errors` | Completed reads, reads without acknowledge |
| `sfp_eeprom_reader_control` | Read now; retry automatically until valid |
| `sfp_eeprom_address`, `sfp_eeprom_data` | Host window into the copy |

There is no calibration storage on this target, so `sfp match` reports
`Could not match to DB` after printing the part number: the module is
identified, but its delay and alpha values are not applied. Supply them with
the WR receive-delay calibration below, or add flash storage.

## PPS

The WR PPS is output on the dock's PMOD0 header with a 20% duty cycle, and an
external PPS is timestamped against the WR time on the same header:

| Signal | PMOD0 pin | J22 pin | FPGA pin | Direction |
| --- | --- | --- | --- | --- |
| `pps_out` | 3 (IO2) | 7 | R16 | 3.3 V output, 20% duty cycle |
| `pps_in` | 1 (IO0) | 11 | N18 | 3.3 V input, pulled down |
| `GND` | 5, 11 | 3, 4 | — | — |
| `+3V3` | 6, 12 | 1, 2 | — | do not connect |

The PMOD column uses the standard PMOD numbering (IO0 to IO3 on pins 1 to 4);
the dock schematic numbers its 2x6 socket J22 differently, so both are given.

The input is sampled eight times per reference cycle (IDES8 on a 500 MHz
clock from the WR reference), so an edge is placed to one nanosecond within
the cycle; `pps_sampler_delay` adds up to 256 IODELAY taps of about 12.5 ps
before the sampler, which refines that by scanning. `pps_timestamper_*`
reports the WR seconds and cycles of the latest edge, the sample index inside
the cycle, whether the WR time was valid and the raw sample word.
A second timestamper watches the generated output (`pps_out_timestamper_*`),
which qualifies the output path without any connection. On this bench it
reports one edge per WR second at cycle 1 of the second: the edge is at the
start of the second plus the timestamper's own input register, so a
cross-board measurement subtracts 8 ns for it.

Read them with `tools/tang_pps.py` over `litex_server` (see the USB and
optical test below); the timestamped offset inside the second is
`cycles x 8 ns + index x 1 ns`:

```sh
python3 tools/tang_pps.py --build build/tang_mega_138k_pro_wr --samples 20
python3 tools/tang_pps.py --build build/tang_mega_138k_pro_wr --output --samples 5
python3 tools/tang_pps.py --build build/tang_mega_138k_pro_wr --scan-delay --tap-step 4
```

The first command clears `pps_timestamper_count`, prints each new edge and
the mean, spread and standard deviation of the offsets; `--output` reads
`pps_out_timestamper_*` instead. `--scan-delay` steps `pps_sampler_delay`
over its 256 taps (two seconds per setting) and reports the tap at which the
timestamp moves to the next sample: the edge sat that many taps (about
12.5 ps each, nominal) before the sample it was first reported at. The delay
is set back to 0 taps at the end.

For the cross-board measurement, connect the peer's PPS output to PMOD0 pin 1
with a common ground, subtract the cable delay, and compare consecutive
timestamps: their spread is the alignment jitter, and their offset from the
second boundary is the alignment, which still needs the receive-delay and
asymmetry calibration below to be absolute.

Against the Acorn (`acorn_wr_nic.py`, PPS on FPGA pin H5 of its P2 header)
over SFP1, the Acorn's PPS edge was timestamped at 208 ns into the Tang's WR
second with the Acorn as master and at 210 ns with the Tang as master, with a
standard deviation of 0.3 ns or less over 20 edges each; the Tang's own output
reads 8 ns on the same bench. The offset is therefore about 200 ns and stable
to below a nanosecond. Swapping the roles does not separate its causes: an
uncalibrated link asymmetry leaves the Tang ahead of its peer by half the
asymmetry in both roles, as do fixed delays in either PPS path.

Timestamping in both directions does separate them. With the Acorn built with
`--with-pps-in` and the Tang's `pps_out` (J22 pin 7) wired to the Acorn's P2
pin 3, the Acorn saw the Tang's PPS 176 ns before its own second (after
subtracting the 2-cycle synchronizer latency read from its own PPS), in
16 ns steps, while the Tang saw the Acorn's 200 ns after its second. Half the
difference, about 188 ns (up to 196 ns with the Acorn's 16 ns resolution), is
the time offset between the boards: the Tang's WR time runs ahead of the
Acorn's. Half the sum, about 12 ns, is the PPS output, wire and input delay of
one direction. The offset is the uncalibrated link asymmetry, about 380 ns of
the 951 ns round trip (Tang to Acorn the longer direction), and is corrected by
the per-board `delta_tx`/`delta_rx` calibration, not by the PPS paths.

Setting the Tang's transmit delay to 384 ns (`sfp_info.sfp_params.dTx` =
384000 ps, `dRx` = 0, then `ptp stop` and `ptp start`) removed it: the Tang
then saw the Acorn's PPS 7 to 8 ns after its second and the Acorn saw the
Tang's 16 ns after its own, an offset within the Acorn's 16 ns resolution,
and `crtt` dropped by the same 384 ns to 567.5 ns. The firmware has no
calibration storage. To try a value, write it into `sfp_info` from the host,
which also restarts PTP; it holds until the next load:

```sh
python3 -m litex_wr_nic.wr --csr-csv <output-dir>/csr.csv --memory-region wr_cpu_ram \
    delays --elf <output-dir>/wrc.elf --tx 384000 --rx 0
```

See [WR management](wr_management.md). This reaches `sfp_info` above the first
32 KiB of the WR CPU RAM only with the full word address decode of the local
memory's host port. To keep a value, build it into the firmware with
`--wr-delays 384000 0` (see [Build](#build)).

A second Acorn on the Tang's SFP0, with another DAC, aligned with the same
384 ns (Tang 7 to 9 ns, Acorn a mean of 16 ns in 16 ns steps, `crtt`
567.2 ns), so the value holds for this Tang and Acorn design pair on both
lanes.

## Receive latency

The GTR's fabric RX clock is the CDR recovered clock divided down to the word
rate. The hardware word aligner moves the 10-bit symbol boundary against that
clock by 0 to 9 bits at each acquisition, and does not report the slip. WR
therefore sees a receive latency that changes by whole bits from one link-up
to the next.

Measured with the default build against the Acorn: after each
`phy_control.reset`, the round-trip delay (`crtt`) took values 0, 2, 3, 4, 5,
6 or 8 bit periods (800 ps each) apart, between 936.5 and 944.6 ns, in both
roles. The FIFO occupancies and alignment events did not change. The slave
puts half of this error into its time, so the time error can reach about 4 ns
depending on the acquisition.

`--fabric-align` fixes this:

- It disables the hardware word aligner. Regenerating LiteEth's SerDes TOML
  with `word_align_enable = false` changes only `q1.ln{0,1}.cfg_fpcs`, from
  0x1FB to 0x1FF.
- It aligns the raw stream on K28.5 in fabric with `CommaAligner`.
- It reports the slip (`9 - position`) to WR as `rx_bitslide`.

`phy_align.position` shows the comma position, and
`phy_control.bitslide_source` selects what WR receives:

| `bitslide_source` | Value reported to WR |
| --- | --- |
| 0 | The manual `bitslide` field |
| 1 | The slip; the default with `--fabric-align` |
| 2 | The position |

On the same bench, 8 acquisitions with the Tang as slave landed at positions
1 to 9, and the firmware reported `bslide` from 0 to 6400 ps. `crtt` stayed
between 954 790 and 954 912 ps. With the Tang as master, 6 acquisitions gave
954 856 to 954 898 ps.

On SFP1 (Acorn `--sfp 1` as master, Tang `--sfp 1` as slave, a separate DAC
cable), 9 acquisitions landed at positions 0 to 9, with `bslide` from 0 to
7200 ps. `crtt` medians stayed between 951 089 and 951 135 ps, and a 120 s
soak in `TRACK_PHASE` gave a clock offset of -0.08 ± 32 ps.

```sh
python3 tools/tang_relink.py --build <output-dir> --cycles 6
python3 tools/tang_relink.py --build build/tang_mega_138k_pro_wr --cycles 6
```

Each cycle sets and clears `phy_control.reset` (keeping `bitslide`), waits for
`phy_status` to report the PHY ready, prints the FIFO occupancies and the
alignment events of the cycle, then waits `--settle` seconds (30 by default)
for the WR handshake: read `crtt` with `stat` in the WR console meanwhile. It
warns when a cycle's FIFO occupancies differ from the first cycle's or when a
cycle saw more than one comma alignment.

`phy_fifo_levels` reports the SerDes interface FIFO occupancies (2 and 14
words on this bench, unchanged across acquisitions). `phy_link_events` counts
comma alignment acquisitions and losses. Neither shows a bit slip: compare
`crtt` from the WR console `stat` across cycles. Without `--fabric-align`, a
constant offset can still be applied through `phy_control.bitslide`, in 800 ps
bit periods, or through the module's receive delay. It holds only until the
next acquisition.

## USB and optical test

![Tang Mega 138K Pro and SPEC-A7 on the bench, linked over SFP fiber](gowin_spec_a7.jpg)

1. Power the Pro dock and connect its programming/debug USB.
2. Connect the selected SFP port to a WR peer, such as SPEC-A7 SFP0/J12,
   using compatible modules and fiber.
3. Select the Tang programming probe and load the SRAM image:

   ```sh
   openFPGALoader --scan-usb
   openFPGALoader -c ft2232 --usb-serial-num TANG_PROBE_SERIAL \
       build/tang_mega_138k_pro_wr/gateware/sipeed_tang_mega_138k_pro.fs
   ```

   Replace `TANG_PROBE_SERIAL` with the Tang probe's serial, particularly when
   Acorn/SPEC probes remain connected. Use `--busdev-num BUS:DEVICE` instead
   if the probe has no unique serial.

4. Start UARTBone on the FPGA UART and open the WR console in another terminal:

   ```sh
   litex_server --uart --uart-port /dev/serial/by-id/FPGA_UART --uart-baudrate 115200
   litex_term crossover --csr-csv build/tang_mega_138k_pro_wr/csr.csv
   ```

   Replace `FPGA_UART` with the actual stable USB path (the second interface
   of the Sipeed debugger). Press Enter for the prompt; the finite console
   FIFO can lose earlier boot output. The physical UART carries Wishbone
   traffic, so a plain serial terminal is not the WR console. GW5 JTAGBone is
   not supported by this target.

5. Assign a unique local MAC, for example `mac set 02:00:00:00:13:80`, before
   protocol experiments. Do not reuse the peer's default MAC. The
   initialization script only runs `ptp stop`, but WRPC restarts PTP on
   link-up; stop it explicitly for diagnostics.

`phy_status` bits 0–4 report TX PLL lock, RX CDR lock, comma alignment,
RX valid and PHY ready; `phy_fifo_levels` and `phy_link_events` add the
SerDes FIFO occupancies and the alignment event counters, and
`phy_control` resets the SerDes/PCS and carries the receive bitslide offset. `{ref,dmtd,rx}_clk_freq_value` report frequency in
Hz, updated approximately once a second against the 50 MHz system oscillator:
expect about 125 MHz for `ref`/`rx` and 62.5 MHz for `dmtd`. These counters
are not an independent frequency reference; `ref`/`rx` measured against the
same gate show the frequency offset between the Tang reference and the peer.
LEDs 0, 1 and 2 expose the WR link, activity and PPS signals.

## Master and slave operation

With the link up and PTP stopped on both boards:

- **Tang slave, peer master**: on the peer `mode master` then `ptp start`; on
  the Tang `mode slave` then `ptp start`.
- **Tang master, peer slave**: on the Tang `mode master` then `ptp start`; on
  the peer `mode slave` then `ptp start`.

`stat` on the slave reports the servo state (`ss`), the reported offset
(`cko`, in ps) and the round-trip delay (`crtt`). `pll stat` reports the
SoftPLL: `HL1` helper locked, `MFL1 MPL1` main frequency and phase locked,
`HY`/`MY` the helper/main commands.

The actuator CSRs describe the servo commands and their application:

| Register | Meaning |
| --- | --- |
| `main_tuning_command` | Latest 16-bit WR main-clock command (32768 neutral) |
| `main_tuning_center` | MS5351 code for a neutral command; nominal `0x100000` |
| `main_tuning_shift` | MS5351 codes per command step, as a power of two |
| `main_tuning_code`, `main_tuning_updates`, `main_tuning_errors` | Applied code, completed and unacknowledged I2C updates |
| `main_tuning_status` | I2C update in progress; fractional configuration valid |
| `main_tuning_control` | Clear `enable` to release the I2C bus to the host master |
| `helper_tuning_command`, `helper_tuning_steps` | Latest helper command and issued PLL phase steps |

The main servo spans ±32768 × 2**shift codes around the center. With the
default `--main-shift 1` this is ±14 ppm in 0.4 ppb steps, so the center
must absorb the frequency offset between the Tang's 25 MHz crystal and the
peer; the bench boards differ by about 49 ppm. Measure it from
`ref_clk_freq_value` and `rx_clk_freq_value` with the main loop at a known
code, or simply from a saturated command (`MY` at 0 or 65535): move the
center by `(offset_ppm × 1e-6) / (217e-6 / 2**20)` codes, about 4830 codes
per ppm, and pass it with `--main-center` or write `main_tuning_center` at
run time. The same center serves the master role, where the Tang free-runs
at the neutral command. Shifts of 3 and 4 remove the need for a center on
this bench but did not phase-lock with the default SoftPLL gains: the I2C
update latency leaves too little margin at that loop gain.

Both roles were tested against SPEC-A7 (SFP0/J12) on this bench with the
bench-calibrated center `810000`:

- Tang slave, `shift=1`: the WR handshake completes with RX timestamp
  calibration, the servo reaches `TRACK_PHASE` within about 30 s and holds
  it. Over a 10-minute run the servo-reported offset had a mean of −0.1 ps
  and a standard deviation of 2.5 ps (extremes −8/+13 ps), the round-trip
  delay stayed within 30 ps, with no helper or main lock loss and no I2C
  errors at about 3900 main-clock updates per second. With `shift=0` a
  15-minute run tracked similarly (σ 6.7 ps, one −66 ps transient).
- Tang master, SPEC-A7 slave: SPEC-A7 tracks the Tang reference in
  `TRACK_PHASE`; over 5 minutes its reported offset had a mean of −0.8 ps
  and a standard deviation of 1.2 ps (extremes −3/+2 ps).

Against the Acorn (`acorn_wr_nic.py`, SFP0 or SFP1), the Tang as master
gave Acorn-reported offsets of 7 to 9 ps standard deviation, but the Tang as
slave of the Acorn gave 30 to 43 ps. Consecutive samples are uncorrelated
(white measurement noise, not wander), and PPSI leaves `TRACK_PHASE` for
`SYNC_PHASE` on any single offset above 120 ps (twice
`WRH_SERVO_OFFSET_STABILITY_THRESHOLD`), so a slave Tang occasionally
re-enters `SYNC_PHASE` for a few seconds; the peaks reached 110 to 134 ps.
The Acorn's transmit clock is not the cause: a second Acorn, with its own
oscillator, tracked the first at 8 to 10 ps in both roles, and the Acorn's
TXPI actuator (`--wr-refclk-tuning txpi`) or `BANDWIDTH="LOW"` on its
reference MMCM did not change the Tang's 30 to 40 ps. Nor does the Tang's
operating point: as slave of the second Acorn, whose clock runs 12 ppm above
the first, its main command sat near the top of its range (61 700 to 64 000
instead of 25 000 to 28 000) with the same 38 ps. The noise arises on the
Tang as slave of an Acorn, while it tracked a SPEC-A7 master at 2.5 ps with an
earlier image; whether the Tang's receive path passes transmit jitter that an
Acorn's own receiver filters out is open, and needs the SPEC-A7 measurement
repeated with the current image. Use the Tang
as master of this pair for clean servo statistics.

These are servo statistics. Absolute accuracy still requires the receive
latency/bitslide calibration, board and module delay and asymmetry
calibration, and independent PPS measurements, as for the other boards.

## WR CPU

`--wr-cpu-type` selects the CPU that runs the WR firmware, as in the diagram
at the top of this guide. Each one has its
own firmware profile, built from the same pinned WRPC sources, and its own
memory:

| `--wr-cpu-type` | CPU | Firmware memory | WRPC's `usleep()` calibration |
| --- | --- | --- | --- |
| `urv` (default) | the uRV embedded in the WR core | a single-cycle LiteX RAM inside the core, which the host reaches at `wr_cpu_ram` (`0x10000000`) | 6941 loops/jiffy |
| `vexriscv` | a LiteX VexRiscv `lite`, instantiated by the core | SoC RAM at `wr_cpu_mem` (`0x40000000`) | 8925 loops/jiffy |
| `ae350` | the device's hardened Andes AE350 (A25), which the SoC owns | the CPU's own fabric memory at `0` | 20799 loops/jiffy |

The output directory defaults to `build/tang_mega_138k_pro_wr` for the uRV and
takes the CPU's name as a suffix for the others. Each CPU needs its own
firmware image, which the target builds unless `--skip-firmware-build` is
given.

### Resources

The same design on the GW5AST-138B with Gowin 1.9.12, SFP0, no analyzer:

| Resource | `urv` | `vexriscv` | `ae350` |
| --- | ---: | ---: | ---: |
| Logic (LUT + ALU) | 11565 | 11805 (+240) | 9545 (−2020) |
| — LUT | 9911 | 10327 | 8391 |
| — ALU | 1654 | 1478 | 1154 |
| Registers | 7793 | 8081 (+288) | 7164 (−629) |
| CLS | 8330 | 8654 (+324) | 7164 (−1166) |
| BSRAM | 87 | 91 (+4) | 83 (−4) |
| DSP | 4 | 0 | 0 |
| `AE350_SOC` | — | — | 1 of 1 |
| Setup-violated endpoints | 0 | 1 | 1 |

The device has 138240 logic cells, 69120 CLS, 340 BSRAM and 298 DSP, so all
three stay under 9% of the logic and 27% of the block RAM. Moving WRPC to the
hard CPU frees about 17% of the design's fabric logic and 14% of its CLS; the
firmware still occupies 64 BSRAM blocks whichever CPU runs it. The uRV's
hardware multiplier is what uses the four DSPs — VexRiscv `lite` has none, and
the AE350's is inside the hard block.

### The VexRiscv

`--wr-cpu-type vexriscv` instantiates a LiteX VexRiscv `lite` inside the WR
core, in the 62.5 MHz WR system clock domain, running from a 128 KiB SoC RAM.
This is the same arrangement as `--wr-cpu-type vexriscv --wr-cpu-memory
integrated` on the Acorn and SPEC-A7 targets, and the only CPU here that takes
a `--wr-cpu-variant`; `lite` is the default and the only qualified variant.

As slave against a SPEC-A7 master, with the same bench-calibrated center, the
servo reached and held `TRACK_PHASE`: over 48 samples the reported offset had
a mean of −0.2 ps and a standard deviation of 2.1 ps (extremes −6/+5 ps),
with the round-trip delay within 21 ps. The master role was not exercised
with this CPU.

### The AE350 hard CPU

The GW5AST-138B contains a hardened **Andes AE350** platform: an A25 RV32
core with instruction and data caches, its own PLIC, and AHB/APB ports into
the fabric. Running WRPC on it leaves the fabric holding only the WR core.

```sh
python3 tang_mega_138k_pro_wr.py --build --wr-cpu-type ae350
```

It needs LiteX at `5940a34ca0b4ee0fd9344f717dc7859aed503d9f` or later, which
exposes `GP_INT` on the AE350 core
([#2629](https://github.com/enjoy-digital/litex/pull/2629)), instead of the
revision pinned above.

Four things differ from the uRV build:

- **Boot.** The A25's reset address is fixed at `0x80000000`, so the SoC ROM
  there holds a two-instruction stub (`lui t0, 0` / `jalr x0, 0(t0)`) that
  jumps to `0x00000000`, where the 128 KiB fabric memory holds the image.
  WRPC keeps its own linker script and layout.
- **Peripherals.** WRPC's window is mapped at `0xe9000000`, inside the CPU's
  uncached peripheral range, and the firmware is built with
  `--peripheral-origin 0xe9000000`. WR decodes address bits 15:2 only, so
  only the base changes. The window must stay uncached: the A25's data cache
  is write-back.
- **Caches.** The A25 resets with both caches disabled, and fetching WRPC
  over the AHB port is then the bottleneck: WRPC measures 512 loops per
  jiffy. The profile enables them in `crt0` through the AndeStar `mcache_ctl`
  CSR (`0x7ca`), which gives 20799 loops per jiffy — against 6941 for the uRV
  build.
- **Interrupt.** The SoftPLL interrupt drives the CPU's first user interrupt
  input, which is a source of the AE350's own PLIC. The firmware enables the
  source and claims and completes every interrupt; a claim that is not
  completed leaves the external interrupt asserted and the servo never holds
  phase. `pll stat` reports `irqs` and `tagcnt` for it. Host reads of firmware
  variables are unreliable here because the write-back cache holds them; read
  the console instead.

`wr_cpu_status` reports WRPC's interrupt request and its reset request for the
CPU. Everything else — `--sfp`, the clock actuators and their CSRs, the MS5351
calibration, the loading and console procedure — is as for the uRV build, with
`build/tang_mega_138k_pro_wr_ae350` as the output directory.

Both roles were tested against SPEC-A7, as above and with the same
bench-calibrated center:

- Tang slave: the WR handshake completes with RX timestamp calibration and
  the servo holds `TRACK_PHASE`. Once settled, the reported offset had a mean
  of +0.3 ps and a standard deviation of 1.9 ps over 41 samples (extremes
  −5/+4 ps), with the round-trip delay within 17 ps.
- Tang master, SPEC-A7 slave: SPEC-A7 tracks the Tang reference in
  `TRACK_PHASE`, with a mean of +0.8 ps and a standard deviation of 1.5 ps
  over 24 samples.

### Timing

The uRV build closes with no setup or hold violations. Each of the other two
CPUs leaves **one endpoint short** on a 125 MHz WR path: the endpoint's packet
filter on the receive clock with the AE350 (124.2 MHz, −0.054 ns), and the WR
PPS generator on the transmit clock with the VexRiscv (122.4 MHz, −0.168 ns).
Raising `maxfan` to 32 changes neither build. The results reported for these
two CPUs are therefore demonstrations on marginal builds, not qualified ones.

## Symbol capture

For a symbol capture, use `LiteScopeAnalyzerDriver` over the same server with
`analyzer.csv` from a `--with-analyzer` build. For example, from the
repository root:

```python
import time
from litex import RemoteClient
from litescope import LiteScopeAnalyzerDriver

output = 'build/tang_mega_138k_pro_wr'
bus = RemoteClient(csr_csv=f'{output}/csr.csv')
bus.open()
analyzer = None
try:
    assert bus.regs.phy_status.read() & 0x17 == 0x17, 'PHY is not ready'
    analyzer = LiteScopeAnalyzerDriver(bus.regs, 'analyzer', f'{output}/analyzer.csv')
    analyzer.configure_group(0)
    analyzer.configure_subsampler(1)
    analyzer.configure_trigger()
    analyzer.run(offset=0, length=1024)
    deadline = time.monotonic() + 5
    while not analyzer.done():
        if time.monotonic() > deadline:
            raise TimeoutError('No capture completion; check the recovered RX clock')
        time.sleep(0.05)
    analyzer.upload()
    analyzer.save(f'{output}/rx.vcd')
finally:
    try:
        if analyzer is not None:
            analyzer.clear()
    finally:
        bus.close()
```

The analyzer runs on the recovered RX clock. Group 0 exposes raw symbols and
RX validity/empty/alignment; select group 1 for decoded data/K/error and ready.
A stopped RX clock cannot complete a capture. Narrow probe groups and a
block-RAM-sized trigger FIFO avoid a large distributed-memory read mux.
The subsampler supports factors 1–16.

## Remaining work

- Calibrate the Tang per board: a 384 ns transmit delay aligns it with the
  Acorn to within 16 ns (see [PPS](#pps)), built into the firmware with
  `--wr-delays` or written from the host, but it belongs to this board pair.
  Split it per board against a calibrated reference and measure the absolute
  accuracy: the servo statistics do not establish absolute timing.
- Add calibration storage so `sfp match` can apply a module's delays, and
  read the diagnostics page (A2h) if module monitoring is wanted.
- PHY loopback and exhaustive 8b/10b error/disparity checking are not
  implemented; the adapter uses LiteX's decoder validity check.
- Qualify the servo with a wider main-clock range: `main_tuning_shift` above
  1 needs SoftPLL gains matched to the I2C update latency.
- Close the last timing endpoint on the 125 MHz WR paths with the VexRiscv
  and the AE350; only the uRV build is clean today (see
  [Timing](#timing)).

The only new VHDL is a flat record adapter around `xwrc_board_common`. The raw
SerDes, codec, resets, clocking and debug logic reuse LiteEth/LiteX. Portable
source preparation selects the inferred upstream shift register and stages
small UART/RAM compatibility changes without changing the Xilinx source list.
