# Linux drivers of the PCIe NIC

| Driver | Directory | Boards |
| --- | --- | --- |
| `litex_nic` | `litex_wr_nic/software/litex_nic` | LiteX Acorn Baseboard Mini: `acorn_liteeth_nic.py`, `acorn_wr_nic.py` (**not tested**). Tang Mega 138K Pro: `tang_mega_138k_pro_liteeth_nic.py --with-pcie` |
| `litepcie`  | `litex_wr_nic/software/kernel` | SPEC-A7 (`spec_a7_wr_nic.py`, `spec_a7_liteeth_nic.py`) and HyVision (`hyvision_pcie_opt01_revf.py`) |

**Not tested:** `litex_nic` has not been tested on hardware with any White Rabbit image yet, nor its PTP
clock and PCIe PTM, nor the WR console over PCIe. It has only been tested with the LiteEth NICs of the Acorn and the Tang.
SPEC-A7 and HyVision, which have not been tested with it either, keep `litepcie`.

Tested on Linux 6.8 with two Acorns connected by SFP0 (`acorn_liteeth_nic.py`, 1000BASE-X), also with one of
them on `litepcie` in the same host. The rates are in [NIC datapath](nic_datapath.md#measured-rates).

A target chooses its driver with `add_pcie_nic(driver=...)`, `litepcie` by default. The PCI IDs are
different (`10ee:e021` for `litex_nic`, `22c2:e021` on the Tang, `10ee:7021`.. for `litepcie`), so that neither driver takes the
boards of the other one and both can be installed. Their MAC addresses and interface names differ too: `litexnicN` and
`liteethN`.

## litepcie

`litepcie` is built with the headers of one image (`csr.h`, `soc.h`, `mem.h`). The checked-in ones are for
the SPEC-A7 White Rabbit image; the build of a SPEC-A7 or HyVision target replaces them, unless
`--skip-software-headers` is used.

An Acorn image older than `litex_nic` also needs this driver, with the headers of its commit. The other way
is to write a new image and to use `litex_nic`.

Known limits of `litepcie`, which `litex_nic` does not have:

- One board per host: the interface names and the MAC addresses are fixed, so the driver does not start on a
  second board.
- It takes any board with one of its PCI IDs, whatever its image, and resets it without checking the
  identifier. With the headers of another image, the interfaces come up and lose all the frames.
- PCIe errors are not handled: after a fatal one the registers read all ones, and the host can freeze.
- With traffic both ways, the TX queue can stay stopped until the watchdog, 60 s later.
- A frame received at the end of a poll can wait for the interrupt of the next one.
- Several register reads per interrupt and per frame limit the throughput.
- The interfaces and the DMAs are not stopped before a reboot.
- The gateware of its boards (`nic/sram.py`) reports an RX slot before its DMA is done.

## litex_nic

```sh
cd litex_wr_nic/software/litex_nic
make clean all
sudo ./init.sh
```

One module runs on several boards, with any ports and link speeds: it reads the addresses of the registers
and the options of the ports in the gateware when it starts. No header has to be generated. It needs Linux 5.10 or
later.

By default the driver supports everything. To build it for some boards or link speeds (Mb/s) only:

```sh
make BOARDS="sqrl_acorn" SPEEDS="1000"
```

The names are the ones in the kernel log (`Board sqrl_acorn, 2 Ethernet ports`), and `modinfo` shows what
a restricted driver was built for. The ports at another speed get no network interface, and a board
without any port left is not used.

The default MAC addresses are `10:e2:d5:01:<board>:<port>`, with the boards of a host numbered in the order
they start. Boards in different hosts so have the same ones: on a common network, set another address on
all but one of the hosts, e.g. `ip link set dev litexnic0 address 02:00:00:00:00:01`.

The driver names the interfaces `litexnicN`, in the order they start. Distributions with udev's predictable names rename
them after their PCIe slot and port, e.g. `enp1s0`, `enp1s0d1` and `enp1s0d2` for the three ports of the board
at `01:00.0`. A name that the host already gives to another interface (`set-name` of netplan, for example) can clash with
these: choose one that is not of this form.

After an image change, `./rescan.py` (in `litex_wr_nic/software`) removes the boards of both drivers from the
PCIe bus, finds them again and loads the driver (`--driver litepcie` for the other one).

**LiteX fix recommended on the Acorn:** the driver resets the SoC when it starts. LiteX's
`ClockDomainCrossing(with_common_rst=True)`, used by LitePCIe's PHY, can then send old words again. With earlier
drivers and images, about 1 driver reload in 6 under traffic ended with a fatal malformed TLP. With `litex_nic` and
its [datapath](nic_datapath.md) this was not seen: 180 reloads out of 180 under UDP traffic both ways, without the
LiteX fix as with it (two Acorns at 5GBASE-R). The fix is not upstream yet. If such an error happens, the driver
stops the interfaces; to recover, run `./rescan.py`: it unloads the driver, removes the board from the bus and
finds it again.

### Link state

Linux knows the state and the speed of the links: `ip link` (`NO-CARRIER` when the link is down), `ethtool litexnic0`,
`/sys/class/net/litexnic0/speed`, and a line in the kernel log at each change (`Link is up, 100 Mb/s, full duplex`).
The driver reads them every second while the interface is up, in one register per port:

| `ethmacN_link_status` | |
| --- | --- |
| Bit 0      | Link up. |
| Bit 1      | Full duplex, as the link partner says. The MAC has no half duplex: with a half duplex partner, frames are lost. |
| Bit 2      | Autonegotiation. 0 when the link has none, or with a 1000BASE-X partner that does not negotiate. |
| Bits 31-16 | Speed in Mb/s, only valid with the link up. |

- A link that goes down and up again at the same speed between two reads is not seen.
- The speed can't be set from Linux: the PHY negotiates it, or it is the one of the image.
- The register is an optional entry of the driver table. Without it (older image, or PHY that doesn't report its
  link: `acorn_wr_nic.py`), the link is always up and has no speed, as before. An older driver ignores it.

### Driver table

The build writes a table in the identifier memory (CSR address `0x800`), after the identifier and its
final 0. It is made of 32-bit words:

| Word | Value |
| --- | --- |
| Magic   | `0x4c4e4943` |
| Version | Version (bits 31-16), number of entries (bits 15-0). |
| Entries | Id (bits 31-24), value (bits 23-0): address of a register, option, name of the board. |
| CRC     | CRC32 of the previous words. |

The ids are in `litex_wr_nic/gateware/driver_table.py` and `litex_wr_nic/software/litex_nic/table.h`. The
driver writes nothing to a board before it has checked the table, and leaves the boards without a table
alone. It ignores the ids it does not know, and refuses another version: increase it for a change that the
older drivers can't ignore.
