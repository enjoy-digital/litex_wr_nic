# LiteEth NIC datapath and driver interface

One Ethernet MAC, one pair of packet SRAMs and one LitePCIe DMA (Writer and Reader, without
descriptor table) per NIC port (`litex_wr_nic/gateware/nic/`, `LiteXWRNICSoC.add_pcie_nic`).

- TX (`LiteEthMACSRAMReader`): the slots started by the driver are fetched ahead, with their read
  requests queued back to back, while the current frame is sent. A frame is sent once it is
  completely in the SRAM.
- RX (`LiteEthMACSRAMWriter`): the write descriptors are queued: a frame is read from the SRAM (one
  64-bit word per cycle) while the previous one is still being written to the host.
- Only the frame crosses the PCIe link: reads are rounded up to 8 bytes, writes to 16 bytes.
- Events (`LiteEthMACEvents`, optional): the driver requests its interrupts and finds everything in the
  host memory. It reads no register to receive and send.

Simulated with the real LitePCIe DMAs on a model of a Gen2 x1 link (500 MB/s, 1.8 us read round trip,
256-byte payloads, 512-byte read requests, 125 MHz, 4 TX slots; `test/test_nic_datapath.py`),
in cycles per frame:

| Frame | TX, serial datapath | TX | RX, serial datapath | RX | RX with header |
| --- | --- | --- | --- | --- | --- |
| 64 bytes   | 457 (0.14 Gb/s) | 68 (0.94 Gb/s)  | 167 (0.38 Gb/s) | 21 (3.05 Gb/s)  | 30 (2.13 Gb/s)  |
| 512 bytes  | 651 (0.79 Gb/s) | 138 (3.71 Gb/s) | 295 (1.74 Gb/s) | 138 (3.71 Gb/s) | 147 (3.48 Gb/s) |
| 1514 bytes | 915 (1.65 Gb/s) | 410 (3.69 Gb/s) | 423 (3.58 Gb/s) | 410 (3.69 Gb/s) | 419 (3.61 Gb/s) |

From 512 bytes the link itself is the limit (without DLLPs: about 5 % less on hardware). These TX
rates are with 256-byte Completions: with a host that splits them in 64 bytes, a 1514-byte frame
takes 500 cycles (3.03 Gb/s). All the ports share the link.

The outstanding read requests (`max_pending_requests`, shared by the ports) limit the TX when the reads
are slow. Simulated with 1514-byte frames, 64-byte Completions and the events:

| Read round trip | 4 requests | 8 requests | 8 requests, with RX at the same time |
| --- | --- | --- | --- |
| 1.8 us (idle)         | 3.03 Gb/s | 3.03 Gb/s | 3.03 Gb/s (RX 3.47) |
| 8 us (under load)     | 1.71 Gb/s | 3.03 Gb/s | 2.89 Gb/s (RX 3.47) |

`acorn_liteeth_nic.py` uses 8, the other targets 4.

## Driver interface

The registers are the same with all the options. Constants (`soc.h`), for each port:

| Constant | Value |
| --- | --- |
| `ETHMACn_RX_SLOTS`, `ETHMACn_TX_SLOTS`, `ETHMACn_SLOT_SIZE` | Slots and size of a host buffer (2048). |
| `ETHMACn_RX_RING`   | 1: the RX slots are used in ring order. |
| `ETHMACn_RX_HEADER` | Bytes of the header before a RX frame: 16, or 0 without header. |
| `ETHMACn_EVENTS`    | 1: with the `sram_events_*` and `sram_reader_command` registers. |

The driver has to be built with the headers of the image: they are in the `driver/` directory of the
build of `acorn_liteeth_nic.py` and `tang_mega_138k_pro_liteeth_nic.py`, which write the RX header by
default. A driver without support for `ETHMACn_RX_HEADER` takes this header as frame data: use an image
built with `--no-rx-header`.

Host buffers (RX and TX): 32-bit address aligned to 8 bytes, not crossing a 4 KB boundary (a PCIe
request must not). A TX address only aligned to 4 bytes corrupts the frames longer than a
Completion.

RX:

- After `sram_writer_enable` is set, the frames are written to the slots 0, 1, .., `RX_SLOTS - 1`,
  0.. in arrival order. A slot which is not cleared (`sram_writer_pending_clear`) stops the ring:
  the next frames wait in the SRAM (`RX_SLOTS` frames), then are dropped and counted
  (`sram_writer_errors`, which also counts the frames longer than 1536 bytes).
- The bits set in `sram_writer_pending_slots` are the slots written and not cleared: always
  consecutive in the ring, from the oldest slot not cleared.
- The address of a slot is read when its transfer starts, after the slot has been cleared: write
  it, then clear the slot.
- With `ETHMACn_RX_HEADER`, the frame is at offset 16 of the buffer (IP header at offset 30) and
  the header is written after it, little-endian:

  ```c
  struct ethmac_rx_header {
      __le16 length;   /* Bytes of the frame (no header, no FCS). */
      __le16 flags;    /* Bit 0: valid. */
      __le32 seq;      /* Frame number since enable was set, from 0. */
      __le64 reserved; /* 0. */
  };
  ```

  A header with its valid flag set means that the whole frame is in the buffer: no register
  has to be read (read the header, `dma_rmb()`, then the rest). The driver clears the first 8 bytes
  of all the headers before `sram_writer_enable`, then a header is new when it is valid and has the
  next `seq` (nothing to clear when a slot is given back).
- The MSI does not push the writes to the host memory: it can arrive before the end of the frame it
  signals. A read of any register after the MSI (as `pcie_msi_vector` in the handler) does. With the
  events, no read is needed (see below).
- At most 1552 bytes are written in a buffer (16 + 1536). The bytes after the frame, up to a multiple
  of 16, are not valid and can be from an older frame: do not use them.
- After `sram_writer_enable` is cleared, no new transfer starts and `sram_writer_pending_slots` reads
  0 once the last one is done: the buffers can then be freed. The ring and `seq` restart from 0.
- Frames received while `sram_writer_enable` is cleared, or set again before the last transfer is done,
  are dropped without being counted.

TX:

- `sram_reader_ready`: less than `TX_SLOTS` frames are started and not done (`sram_reader_level`).
  Frames are sent in the order they are started.
- A bit of `sram_reader_pending_slots` is set (with the MSI) once the frame has been read from the
  SRAM: its host buffer and its slot are free. It stays set until `sram_reader_pending_clear`: clear
  it before the slot is started again.

Events (`ETHMACn_EVENTS`), once `sram_events_enable` is set (before `sram_writer_enable`; while it is 0,
each frame gives an interrupt, as without the events):

| Register | Use |
| --- | --- |
| `sram_events_rx_arm`      | Write the `seq` of the next RX frame: one RX interrupt is sent when this frame is written, at once if it already is. |
| `sram_events_tx_arm`      | Write a number of TX frames: one TX interrupt is sent when the TX status has reached it, at once if it already has. |
| `sram_events_status_addr` | Host address of the TX status, 16 bytes aligned to 16: number of frames done (`__le32`, since the reset), then 0. |
| `sram_events_tx_count`    | The same number, to start from (the driver writes it to the status before the enable). |
| `sram_events_rx_usecs`, `sram_events_rx_frames` | Moderation: the RX interrupt is sent this time after the frame (0 to 1023 us), or when this number of frames is waiting. |
| `sram_reader_command`     | `slot << 16 \| length`: starts a frame, in place of the slot, length and start registers. |

- An interrupt is only a hint: the driver looks at the host memory, then writes `rx_arm` with the next
  `seq` it waits for, whatever it has found. If the MSI has overtaken its frame, the frame is not seen
  yet but the gateware knows that it is written: it sends another MSI. A frame can't be missed, without
  any register read and without order between the MSI and the data.
- There is no interrupt between an interrupt and the next request: nothing to mask while polling. With
  a MSI shared by the ports, a driver that has requested nothing for a port can ignore the MSI.
- The TX status is written when no RX frame is waiting, else once a quarter of the slots is done. It is
  up to date before a TX interrupt is sent. The slot of a frame counted there can be started again
  (`sram_reader_pending_slots` is not used).
- To restart the TX from an empty ring, read `sram_reader_level` first (it has to be 0), then
  `sram_events_tx_count`: frames of a TX that was stuck can be sent between the two reads.
- `sram_writer_pending_slots` also covers the status writes when `sram_writer_enable` is cleared: once
  it reads 0, nothing is written anymore.

The driver with the events: the skbs are freed when they are copied, the TX interrupt is only requested
when the TX ring is full (for half of the slots free), and the moderation is set with
`ethtool -C liteeth0 rx-usecs 10 rx-frames 8` (default: 10 us, half of the slots).

One MSI is shared by all the ports: they are all handled by the CPU of this interrupt. Either
`echo 1 > /sys/class/net/liteeth0/threaded` (one NAPI thread per port, that can run on another CPU), or
`acorn_liteeth_nic.py --pcie-msi msi-x` (one vector per port and direction, not verified on hardware).
A multi-vector MSI needs interrupt remapping (IOMMU) in the host with Linux on x86, MSI-X does not.

Measured on an Acorn Baseboard Mini (PCIe Gen2 x1, two ports at 5GBASE-R with 16 RX slots, SFP0 to SFP1
DAC, i7-12700K, Linux 6.8, driver with `ETHMACn_RX_RING`/`ETHMACn_RX_HEADER` support):

| | Datapath before | This datapath | With the events |
|---|---|---|---|
| TX slots, read requests | 4, 4 | 4, 4 | 16, 8 |
| TCP, each way alone | 835 / 873 Mb/s | 991 / 1140 Mb/s | 3000 / 2990 Mb/s |
| TCP, both ways at once | | | 1460 Mb/s each way |
| TCP, `gro_flush_timeout` 20000, `napi_defer_hard_irqs` 1 | 968 Mb/s | 1200 / 1220 Mb/s | 3090 Mb/s |
| UDP, 1400 bytes | 903 Mb/s | 1190 Mb/s, 0.03 % loss | 3000 Mb/s, 0.13 % loss at most |

Without the events the link is not the limit: the driver reads `sram_writer_pending_slots` once per interrupt,
with about one interrupt per frame, and the 4 TX slots are often all in use. With them it is close to the
3.03 Gb/s of the simulation. Two ports joined by a cable share the PCIe link: each frame crosses it twice, once
in each direction, hence half of the rate each way when both ways are used at once.
