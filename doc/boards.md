# Board targets and builds

All WR targets use the same pinned WR core, firmware overlays and host/WR
clock crossings. Board clock actuators and physical connections differ:

| Target | FPGA / PHY | WR clock control | Console / WR SFP |
| --- | --- | --- | --- |
| `acorn_wr_nic.py` | CLE-215+, XC7A200T / GTP | Main and helper MMCM; optional main GTP TXPI | Baseboard Mini USB UART; SFP0, or `--sfp 1` (`--baseboard standard`: SFP0, see below) |
| `spec_a7_wr_nic.py` | SPEC-A7 / GTP | Main AD5683R ×2, helper AD5683R ×1 | USB UART; SFP0 / J12 |
| `hyvision_pcie_opt01_revf.py` | XC7K70T / GTX | Main and helper MMCM | J7 UART, pins 37/38; SFP0 / CN1, or `--sfp 1` for CN2 |
| `tang_mega_138k_pro_wr.py` | GW5AST-138B / LiteEth raw SerDes | Main MS5351 PLL fraction (I2C), helper GW5A PLL phase steps | USB UARTBone/WR console; SFP0, or `--sfp 1` |
| `acorn_liteeth_nic.py` | CLE-215+, XC7A200T / GTP | Ethernet only, no WR | `--eth-ports`: Baseboard Mini `sfp0,sfp1` (default), Standard `sfp0` |
| `tang_mega_138k_pro_liteeth_nic.py` | GW5AST-138B / LiteEth raw SerDes, RGMII | Ethernet link check, or PCIe NIC (`--with-pcie`), no WR | UARTBone; `--eth-ports`: `sfp0` (default), `sfp1`, `rj45`, several with PCIe |
| `spec_a7_liteeth_nic.py` | SPEC-A7 / GTP | Ethernet only, no WR | `--eth-ports`: `sfp0` (J12, default) or `sfp1` |
| `spec_a7_bringup.py` | SPEC-A7 XC7A35T / optional GTP | Bring-up SoC, no WR | USB UART; optional Ethernet on `--eth-sfp 0` (J12) or `1` |

`spec_a7_platform.py` defines board resources; it is not a separate design.
The WR wrapper supports Artix-7 GTP and Kintex-7 GTX. The direct TXPI backend
is GTP-specific; HyVision tunes its GTX reference with the MMCM backend.

The [Tang Mega 138K Pro guide](tang_mega_138k_pro.md) describes its separate
Gowin/GHDL build, dependencies, clock actuators and hardware tests. Its
portable 8-bit PHY integration reuses LiteEth's raw SerDes and LiteX 8b/10b.
It reads the SFP EEPROM through the gateware, outputs the WR PPS and
timestamps an external PPS on its PMOD0 header. `--wr-cpu-type` runs the WR
firmware on the embedded uRV, on a LiteX VexRiscv or on the device's hardened
AE350 hard CPU.

Acorn, SPEC-A7 and Tang Mega 138K Pro have been exercised as both WR master
and slave. HyVision needs hardware qualification of link acquisition, tuning
range and both roles. A successful FPGA build does not establish WR lock, independent PPS
alignment or jitter. Absolute accuracy requires the board/module delay and
link asymmetry calibration, checked with an independent timing instrument.

## Reproducible WR build

Install the clean Python repository revisions listed in
[wr_bench_sources.json](wr_bench_sources.json), plus the listed Vivado and
RISC-V toolchain versions. Use an isolated environment or `PYTHONPATH` so
these revisions take precedence over other editable installations. The
firmware builder obtains its pinned WRPC revision and submodules; the core
builder obtains the pinned WR HDL revision and submodules. A reused WR HDL
checkout at a different revision is rejected with recovery instructions.

From the repository root, build sequentially: firmware filenames are shared
between boards. Choose a new output directory for each build:

```sh
python3 tools/build_wr_bench.py --board acorn --output build/wr-acorn
python3 tools/build_wr_bench.py --board spec --output build/wr-spec
python3 tools/build_wr_bench.py --board hyvision --output build/wr-hyvision
```

This helper verifies the Python revisions, builds the default uRV/private
128 KiB profile and checks the final Vivado timing report. Firmware flash
writes/erases are disabled and calibration changes stay in RAM. The output
contains the programming image, matching CSR map, firmware and a manifest
with source revisions and image hashes. Keep generated evidence under
`build/`, outside commits.

For Acorn's optional TXPI actuator:

```sh
python3 tools/build_wr_bench.py --board acorn --wr-refclk-tuning txpi --output build/wr-acorn-txpi
```

`--pll-trace-decimation 16` also enables the SoftPLL trace and FPGA sensors.
SPEC's trace profile omits the PCIe NIC/PTM to fit the device; use the default
profile to check the full NIC build. See [PLL capture](wr_loop_response.md).

For normal firmware with persistent storage, build through the board target:

```sh
python3 acorn_wr_nic.py --build --skip-software-headers --output-dir build/acorn
python3 spec_a7_wr_nic.py --build --skip-software-headers --output-dir build/spec
python3 hyvision_pcie_opt01_revf.py --build --skip-software-headers --output-dir build/hyvision
```

These targets build board-specific firmware automatically. When reusing
separately built firmware, pass `--skip-firmware-build` and use the matching
`--target acorn`, `spec_a7` or `hyvision` in `litex_wr_nic/firmware/build.py`.
The optional CPU/memory configurations are described in
[WR integration](wr_integration.md) and the README; their resource and timing
checks are separate from the default board profile.

## Connections and tuning

The [USB bench guide](wr_usb_bench.md) covers Acorn/SPEC SRAM programming,
stable UART paths, role selection and per-board master trim. It requires USB
UART/JTAG, compatible SFP modules and fiber, without a PCIe host connection.
For a physical XC7A35T SPEC, use the converted `.bin` generated by the helper;
the NIC targets synthesize for XC7A50T. Do not load the unconverted 50T `.bit`
onto a 35T. The bring-up target builds for 35T directly.

HyVision brings the shared WR/LiteX UART out on J7, the DVP header on the top
edge: pin 37 is DTX (FPGA T19, transmit) and pin 38 is DRX (U19, receive), at
115200 baud. The [board page](hyvision_pcie_opt01_revf.md) has the connector
pin map, adapter wiring and ground options. JTAGBone uses J11 or J13; the
target header documents the pinout. PPS is DVP.LVAL / U20, and the WR
reference clock is DVP.FVAL / T18.
The platform defines separate `sfp_mod_abs` and rate-select pads; module
presence uses `sfp_mod_abs`, with RS0/RS1 driven low for 1.25 Gb/s operation.

HyVision's MMCM commands now use `WRMMCMBackend`, crossing coherently from
`wr_sys` to the 200 MHz PSCLK. Integer MMCM division is required for fine
phase shifting. The nominal command rate is
`abs(code - 32768) / 2**19` phase shifts per PSCLK, with one outstanding
shift and a completion watchdog. This replaces the legacy `ps_gen` cadence;
old trim and loop measurements must be repeated. The `hyvision` firmware
profile starts with the Acorn MMCM PI settings, pending hardware tuning.
Neither board should use another unit's master trim as a universal default.

GTX readiness clears immediately on loss of reset completion or CPLL lock,
and asserts after synchronization to the recovered RX clock.

The GTX wrapper selects `GTGREFCLK` for the fabric-generated reference and
`GTREFCLK0` for a dedicated reference, following
[UG476](https://docs.amd.com/v/u/en-US/ug476_7Series_Transceivers).
Vivado reports the existing fabric-reference DRC (REQP-49 on GTP, REQP-52
on GTX): this clock input is intended for test use and has lower performance
than a dedicated transceiver reference. Build success does not qualify its
optical performance or jitter.

Acorn SFP EEPROM routing still requires the baseboard jumper/physical checks
in [the bench guide](wr_usb_bench.md); a WR link alone does not verify module
identification or a calibration database match.

## Ethernet ports of the LiteEth NICs

`acorn_liteeth_nic.py`, `tang_mega_138k_pro_liteeth_nic.py` and
`spec_a7_liteeth_nic.py` take the same options (`litex_wr_nic/eth_ports.py`):

- `--eth-ports`: the connectors to use, comma-separated, one NIC interface each
  in this order (`ethmac0`, `ethmac1`...). Each target accepts its board's
  connectors.
- `--sfp-phy`: the line standard of the SFP cages, `1000basex` by default. The
  SFP cages of a NIC run at one rate (they share the Acorn's GTP Ethernet PLL, or
  the Tang's Q1 SerDes configuration). RJ45 ports are RGMII (10/100/1000).

| Target | `--eth-ports` (default) | `--sfp-phy` |
| --- | --- | --- |
| `acorn_liteeth_nic.py` (Baseboard Mini) | `sfp0`, `sfp1` (`sfp0,sfp1`) | `1000basex`, `2500basex`, `5gbaser` |
| `acorn_liteeth_nic.py --baseboard standard` | `sfp0` (`sfp0`) | `1000basex`, `2500basex`, `5gbaser` |
| `tang_mega_138k_pro_liteeth_nic.py` | `sfp0`, `sfp1`, `rj45`; SFP cages first, several with `--with-pcie` (`sfp0`) | `1000basex`, `2500basex` (both cages, PCIe) |
| `spec_a7_liteeth_nic.py` | `sfp0` or `sfp1`, one at a time (`sfp0`) | `1000basex` |

`10gbaser` (10.3125 Gb/s) is the name for the next standard. On the Acorn the
GTP reaches 6.6 Gb/s at most (5GBASE-R at best); the GW5 SerDes reaches 12.5
Gb/s, with one PLL per lane (mixed rates possible).

2500BASE-X on the Acorn (`A7_2500BASEX32`, `litex_wr_nic/gateware/a7_2500basex.py`)
uses the GTP's 4-byte interface: 78.125 MHz user clock, 8b/10b in fabric on four
code-groups per clock and LiteEth's 32-bit PCS, as on the Tang
(`litex_wr_nic/gateware/basex32.py`). LiteEth's `A7_2500BASEX` (8-bit PCS at
312.5 MHz) missed timing on the Acorn. Two clocks per direction at the GTP fill
its clock region with the PCIe GTP, so the second SFP PHY takes its TX clocks
from the first. Tested on a Baseboard Mini against the Tang 2500BASE-X image over
DAC cables: timing met (WNS +0.26 ns), both links up, 0 CRC errors, UDP 1.18-1.19
Gbit/s with 0 loss from the Acorn, TCP about 1.0 Gbit/s into the Acorn (host
DMA/driver bound).

5GBASE-R on the Acorn (`A7_5GBASER`, `litex_wr_nic/gateware/a7_5gbaser.py`)
wraps LiteEth's `A7_GTP_5G_BASER`: 64b/66b PCS, 64-bit datapath at 161.13 MHz
(the MAC's width, no converter). The MAC's preamble/CRC/padding stages run in
sys (64-bit at 125 MHz, 8 Gb/s; at 161.13 MHz its CRC checker missed timing by
1 ns), only its CDCs and packet FIFOs at the PHY clocks. The QPLL VCO (2.578125 GHz, 16.5 x 156.25 MHz)
needs a 171.875 MHz reference, which the Ethernet fabric PLL makes from the
200 MHz clock instead of 156.25 MHz (`eth_phy_status.eth_pll_locked`). Each PHY
has one MMCM per direction (TXOUTCLK/RXOUTCLK at 322.27 MHz to the GTP's
xxUSRCLK and xxUSRCLK2): with both SFP ports the second takes its TX clocks from
the first, as at 2500BASE-X, to stay within the 12 clocks of the GTP's clock
region. Only the first PHY resets the shared QPLL and the second follows its
reset: `ethphy0_reset` resets both SFP ports, `ethphy1_reset` only SFP1. No
link-down reset: the PCS restarts its RX side when it cannot reach block lock.
Each PHY has loopback and PRBS31 CSRs (`ethphyN_control`, `ethphyN_status`,
`ethphyN_rx_prbs_errors`). In near-end PMA loopback, TX and RX polarities that
differ invert the data (block lock, but PRBS31 errors): the `sfp_polarity` CSR
(there on both baseboards at 5GBASE-R) sets them equal for loopback tests (Mini:
`rx` 0, then back to 1 for a cable).
Media: passive DAC cables or multirate modules (10G SFP+ optics with a fixed-rate
CDR do not pass 5.15625 Gb/s; the NIC has no SFP rate-select control). The PCIe
Gen2 x1 link (about 3.2 Gb/s of payload, shared by both ports) bounds the host
throughput. Status: built with Vivado 2023.2 (timing-driven place/route
directives for 5GBASE-R), timing met with SFP0 (WNS +0.075 ns, sys) and with
SFP0+SFP1 (WNS +0.03 to +0.34 ns from one build to the next, sys); the GTP's
clock region (X0Y4) then uses all of its 12 clocks. Tested on a Baseboard Mini
(bitstream in RAM), SFP0 to SFP1 over a passive DAC cable, `liteeth1` in a
network namespace of the same host: both links up, PRBS31 without errors over
30 s in each direction (BER below 2e-11), PRBS31 without errors and link up in
both GTP loopbacks (`sfp_polarity.rx` 0), ping flood without loss, no interface
errors; iperf3 TCP about 540 Mbit/s each way (2500BASE-X on the same loop: about
510 Mbit/s), UDP about 230 Mbit/s received with the rest dropped for lack of a
free RX slot (`ethmacN_sram_writer_errors`): the host path (driver, one PCIe
Gen2 x1 link carrying both ends) bounds it, not the line rate. 32 RX slots
(`--eth-rx-slots 32`, the most the NIC supports) only gave TCP 572 Mbit/s.
No 5GBASE-R link partner other than the Acorn itself has been tested yet.

### Acorn flash updates over PCIe

`acorn_liteeth_nic.py --with-spi-flash` adds an SPI flash master (LiteSPI, CSRs
only, clock through STARTUPE2), the ICAPE2 CSRs and a delayed reload from the
flash to the NIC image. `tools/acorn_flash.py` then updates the flash from the PCIe
host, without a JTAG cable (`tools/tang_flash.py` must be next to it; root, the
NIC driver can stay loaded except for `--reload`):

```sh
python3 tools/acorn_flash.py --pcie 0000:05:00.0 --csr-csv <running image>/csr.csv # Contents, boot status.
python3 tools/acorn_flash.py --pcie 0000:05:00.0 --csr-csv <running image>/csr.csv \
    --bin <new image>/gateware/sqrl_acorn_operational.bin --reload
```

The flash holds two images, which every build produces:

| Offset | File | Role |
| --- | --- | --- |
| 0x000000 | `sqrl_acorn_fallback.bin` | Started first, jumps to the operational image; runs itself when that one does not configure (CRC error, 2 s watchdog) |
| 0x400000 | `sqrl_acorn_operational.bin` | The image that updates replace |

An update only writes the operational image, so an interrupted one leaves a board
that still starts with flash access. An image that configures but does not work on
PCIe is not detected and needs JTAG. The tool checks files and flash contents with
the bitstream's own CRC and refuses files built for another FPGA, for the other
place or without `--with-spi-flash` (marked with USR_ACCESS), and an update
without a complete fallback image at 0. After `--reload` it reads the boot status
and fails when the fallback image runs. The fallback image loads in x1 after the
watchdog: after a cold boot it may appear on PCIe only after a rescan.

To install both images the first time, either `--build --flash --with-spi-flash`
over JTAG, or, from an image with the option loaded in RAM (`--load`), the tool
with `--fallback <image>/gateware/sqrl_acorn_fallback.bin` as well (`--dump`
saves the previous contents first). While the fallback image is written the flash
has no boot image: do not power cycle, and rerun the command if it fails.

Tested on a CLE-215+ on the Baseboard Mini, with the two 5GBASE-R ports: first
installation over PCIe from an image in RAM, 6 reloads, then two damaged operational
images. With an erased 64 KB block the fallback image was back on PCIe 5 s after the
reload (CRC error), with a blank header after 6 s (watchdog); the operational image
was then written again over PCIe from the fallback image. After a power off of the
host, the operational image started from the flash and the host found it at boot,
without a rescan. Not tested: a cold boot with a damaged operational image.

### Acorn baseboards

`--baseboard` (`acorn_liteeth_nic.py`, `acorn_wr_nic.py`) selects the LiteX Acorn
Baseboard: `mini` (default) or `standard` (`litex_wr_nic/acorn_baseboard.py`).
Both take the Acorn in an M.2 connector but route its GTP lanes differently:

| Acorn pins (TX / RX) | GTP | Mini | Standard |
| --- | --- | --- | --- |
| B4 / B8 | X0Y4 | SFP1 | ECP5 link |
| D5 / D11 | X0Y5 | SFP0 | PCIe x1 edge |
| B6 / B10 | X0Y6 | SATA | M.2 SSD |
| D7 / D9 | X0Y7 | PCIe x1 edge | SFP |

The Standard baseboard also has an ECP5 with the RJ45 port (KSZ9031 RGMII PHY),
the SFP's I2C/LOS/fault pins and the USB UART: the Acorn reaches none of them.
An RJ45 NIC port on it would need an ECP5 design bridging the RGMII PHY to the
Acorn over their SerDes link (not available). The Acorn UART pins are on headers
J15 (TX, CLKREQ#) and J4 (RX, SMB_ALERT#, 1.8 V), and its JTAG is chained after
the ECP5's (or alone with the J12 bypass jumper).

The Standard support is written from the baseboard schematic (rev 0.95) and is
not tested on hardware. To check on a Standard baseboard:

- `acorn_liteeth_nic.py --baseboard standard`: PCIe enumeration (the PCIe GTP on
  X0Y5), the SFP link at 1000BASE-X, then `--sfp-phy 2500basex` and `5gbaser`.
- The SFP polarity: the baseboard swaps the SFP TX pair and the Acorn's polarity
  on that lane is not documented. The default is the Mini's (TX 0, RX 1); the
  `sfp_polarity` CSR (`tx`, `rx` fields) changes it without a rebuild.
- `acorn_wr_nic.py --baseboard standard`: the WR link on the SFP (no SFP EEPROM
  reachable: the WR core's I2C goes to the baseboard's I2C-SPI bridge).

## Ethernet and bring-up builds

These designs do not include WR firmware or the WR console:

```sh
python3 acorn_liteeth_nic.py --build --skip-software-headers --output-dir build/acorn-liteeth
python3 tang_mega_138k_pro_liteeth_nic.py --build --output-dir build/tang-liteeth
python3 tang_mega_138k_pro_liteeth_nic.py --build --with-pcie --eth-ports sfp0,sfp1 --with-spi-flash --pcie-serdes-csr <x4.csr> --skip-software-headers --output-dir build/tang-pcie-nic
python3 spec_a7_liteeth_nic.py --build --skip-software-headers --output-dir build/spec-liteeth
python3 spec_a7_bringup.py --build --output-dir build/spec-bringup
python3 spec_a7_bringup.py --build --with-hyperram --with-etherbone --output-dir build/spec-bringup-etherbone
```

The Tang link check reports PHY, PCS and link-partner status and the SerDes
clock frequencies over UARTBone; see the
[Tang guide](tang_mega_138k_pro.md#pll-a-or-pll-b). With `--with-pcie` the same script builds a
PCIe NIC on the SFP cages or the RJ45 port; see the
[Tang guide](tang_mega_138k_pro.md#pcie-nic).
Without a PCIe host, `acorn_liteeth_nic.py` reports the PCS links in
`eth_link_status` (one bit per `--eth-ports` port, SFP0/SFP1 by default; link up
is autonegotiation complete at 1000BASE-X/2500BASE-X, block lock without high
BER at 5GBASE-R) over JTAGBone.
On Acorn, `acorn_wr_nic.py --sfp 1` moves the WR link to SFP1; the baseboard
has a single SFP I2C bus, which the WR core keeps using. Against the Tang
on SFP1 with both cages populated, the WR core read the module and the link
locked as on SFP0.

`--with-pps-in` timestamps a PPS input on the Acorn's P2 pin 3 (AIO2_N,
FPGA J2; baseboard J4 pin 4) against the WR time, one sample per 16 ns WR
cycle (`pps_timestamper_*`), and the generated PPS (P2 pin 5, H5) through the
same synchronizer (`pps_out_timestamper_*`) as the latency reference. P2 pin 1
is GND and pin 6 is 3.3 V; J4 numbers the same pins in reverse order.

For the bring-up SoC, `--with-ethernet` selects the CPU Ethernet path instead
of Etherbone. Install the LiteX CPU software dependencies and a compatible
RISC-V compiler for this target's BIOS. HyperRAM uses a direct, uncached bus.
With Ethernet enabled, its fabric PLL reference uses the QPLL `GTGREFCLK`
input. Inspect final timing and utilization for the exact options you build.
