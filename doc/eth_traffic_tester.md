# Ethernet traffic tester

FPGA to FPGA tests at line rate, without PCIe, the driver and the host in the data path: `--with-traffic-tester` adds
a frame generator and a frame checker between each PHY and the MAC (`litex_wr_nic/gateware/eth_traffic.py`),
`tools/eth_traffic.py` runs the tests. For the 64-bit PHYs: `5gbaser` on `acorn_liteeth_nic.py`, `5gbaser` and `10gbaser`
on `tang_mega_138k_pro_liteeth_nic.py`. It is useful when the host is slower than the line, e.g. the PCIe x1 of the
Acorn in a Baseboard Mini, and to tell a link error from a loss in the MAC or the host.

```sh
python3 acorn_liteeth_nic.py             --build --sfp-phy 5gbaser --with-traffic-tester ...
python3 tang_mega_138k_pro_liteeth_nic.py --build --sfp-phy 5gbaser --with-traffic-tester --with-pcie --eth-ports sfp0,sfp1 ...
```

Each end of the link is `BUS,CSR_CSV,PORT`: a PCI address (as root; the driver can stay loaded) or the port of a
`litex_server`, the `csr.csv` of the running image, the `n` of `ethphyN`:

```sh
A="--a 0000:01:00.0,tang/csr.csv,0"
B="--b 0000:05:00.0,acorn/csr.csv,1"
sudo python3 tools/eth_traffic.py $A $B                                  # Both ways, 64 to 1518 bytes, line rate.
sudo python3 tools/eth_traffic.py $A $B test --length 64-1518 --time 600 # Soak, all the lengths in turn.
sudo python3 tools/eth_traffic.py $A $B test --length 1518 --rate 50 --direction ab
sudo python3 tools/eth_traffic.py $A $B latency                          # Round trip between the PHY interfaces.
sudo python3 tools/eth_traffic.py $A $B status                           # Counters, also of the hosts' frames.
```

- `lost`: frames sent and not received at all; `bad FCS`: received damaged. The exit code is 1 when there is one.
- The frames of the hosts do not go through during a test; the ports are given back at the end. After a test that was
  killed: `stop`.
- Without a test, the checker counts the frames of the normal traffic: `rx_other_frames`, `rx_crc_errors`.
- `latency`: the frames carry the time they leave and echo the one of the last frame received, so the clocks
  of the boards do not have to be synchronous. It covers the TX and RX of both PHYs and the cable both ways, seen
  with the resolution of the `eth_tx` clock; the average is better than that.
- Lengths include the FCS. Rates include the preambles and the smallest gaps: 100 % is the line rate.

The frame format is at the top of `eth_traffic.py`; the EtherType is 0x88b5 (IEEE 802 local experimental).

The Acorn needs a LiteEth with the fix of the XGMII transmitter for queued frames of different lengths: without it,
the lengths that change from frame to frame (`64-1518`) lose frames that are not link errors.

## Results

5GBASE-R, Tang Mega 138K Pro and Acorn (Baseboard Mini, `sfp0,sfp1`) in the same PC, passive DAC cables, with an earlier
revision of both images:

- Both ways at the same time, both links at once, all the lengths from 64 to 1518 in turn: 5.5 billion frames in 30 min,
  none lost or damaged. The host reaches 3.2 Gb/s one way with the Acorn on PCIe Gen2 x1.
- Rate sent: 100 % by the Acorn. 95.5 % (64 bytes) to 99.6 % (1518 bytes) by the Tang, whose transmitter only starts frames
  on the first of the 8 bytes of a word.
- Round trip: 0.82 to 0.84 us, 0.80 to 0.86 us from one frame to another.
- It showed the Tang's SFP1 losing its link for about 10 us, 8 to 21 times per 90 s: fixed by the SerDes signal detect
  threshold, see "SFP1's receiver at 5GBASE-R" in the [Tang guide](tang_mega_138k_pro.md#10gbase-r).
- Acorn without the LiteEth fix above: 12.5 % of the frames lost with `64-1518`, none with a fixed length but the first ones.

10GBASE-R, the two cages of the Tang Mega 138K Pro linked by a passive DAC cable: both ways at the same time, 64 to 1518
bytes, 916 million frames each way in 10 min, none lost, 2 damaged. Rate sent: 95.5 % (64 bytes) to 99.7 % (1280 bytes).
Round trip: 0.63 us.

5GBASE-R, two Acorns (Baseboard Mini) in the same PC, SFP0 to SFP0 over a passive DAC cable: both ways at the same time at
100 % of the line rate, 64 to 1518 bytes, 92.5 million frames each way in 2 min, 2 lost and 20 damaged. PRBS31 shows the
errors of this cable too (about 1 bit in 10^11) and the loopbacks inside the boards have none. Round trip: 0.41 us.
