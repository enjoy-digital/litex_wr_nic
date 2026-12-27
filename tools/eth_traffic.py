#!/usr/bin/env python3

#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Ethernet link test between two FPGA ports at line rate, without PCIe and the host in the data path.

Needs images built with --with-traffic-tester (acorn_liteeth_nic.py or tang_mega_138k_pro_liteeth_nic.py, with
the 5gbaser or 10gbaser PHYs). Each end is BUS,CSR_CSV,PORT: BUS is a PCI address (as root, on the
host of the board; the driver can stay loaded) or the port of a litex_server, CSR_CSV the csr.csv of the running
image and PORT the n of its ethphyN:

    python3 tools/eth_traffic.py --a 0000:01:00.0,tang/csr.csv,0 --b 0000:05:00.0,acorn/csr.csv,0
    python3 tools/eth_traffic.py --a ... --b ... test --length 1518 --length 64-1518 --rate 50 --time 60
    python3 tools/eth_traffic.py --a ... --b ... latency
    python3 tools/eth_traffic.py --a ... --b ... status

- test (default): frames both ways (or --direction ab/ba), for each frame length (with the FCS; MIN-MAX: all the lengths in
  turn). Rates: of the line rate with the preambles and the smallest gaps. Frames sent and received are counted once
  the line is empty: "bad FCS" are the ones received damaged, "lost" the ones not received at all.
- latency: round trip between the PHY interfaces (TX and RX of both PHYs, cable both ways), with short frames at a
  low rate.
- status: the counters, without changing the ports. They also run without a test: "other_frames" are then the ones for
  the MAC.
- start: only sends (--rate, --length), e.g. to a host at the other end; stop: gives the ports back to the MAC.

While a test runs, the hosts do not receive the frames of the two ports, and the ones they send are discarded (with
--direction ab/ba, those of the receiving end still go on the line, for nobody). The ports are given back to their
host at the end, also when the test is interrupted. All the commands but start and stop read ethphyN_status, which
clears its latched bits (block lock lost, high BER).
"""

import argparse
import signal
import sys
import time

LENGTH_MIN = 64
LENGTH_MAX = 1518
LENGTHS    = [(n, n) for n in (64, 128, 256, 512, 1024, 1280, 1518)] + [(64, 1518)]
OVERHEAD   = 20 # Preamble and smallest gap, bytes.
GAP_MAX    = 2**20 - 1

LINK_UP    = 0b100 # ethphyN_status.

class TrafficError(Exception):
    pass

# Port ---------------------------------------------------------------------------------------------

class Port:
    """Traffic tester of an ethphyN."""
    counters = {
        "tx" : ["frames", "bytes", "cycles", "round_trips", "round_trip_min", "round_trip_max", "round_trip_sum"],
        "rx" : ["frames", "bytes", "cycles", "missing_frames", "late_frames", "crc_errors", "other_frames"],
    }
    def __init__(self, bus, port, name):
        self.bus, self.name, self.port = bus, name, port
        self.prefix = f"ethphy{port}_"
        try:
            self.clk_freq  = int(self.constant("traffic_tx_clk_freq"))
            self.data_rate = int(self.constant("traffic_data_rate"))*1e6
            self.cycles_per_word = int(self.clk_freq*64/self.data_rate) # As the generator.
            self.reg("traffic_control")
        except AttributeError:
            raise TrafficError(f"{name}: no traffic tester on {self.prefix[:-1]} in this csr.csv "
                "(image without --with-traffic-tester, or another port).") from None

    def constant(self, name):
        return getattr(self.bus.constants, self.prefix + name)

    def reg(self, name):
        return getattr(self.bus.regs, self.prefix + name)

    def link_up(self):
        return bool(self.reg("status").read() & LINK_UP)

    def enable(self, tx, rx):
        self.reg("traffic_control").write(tx | (rx << 1))

    def sync(self):
        """The writes before this read are done (a litex_server does not answer to them)."""
        self.reg("traffic_status").read()

    def configure(self, lengths, gap):
        self.reg("traffic_length").write(lengths[0] | (lengths[1] << 16))
        self.reg("traffic_gap").write(gap)

    def clear(self):
        self.reg("traffic_command").write(0b10)

    def wait_sent(self, timeout=2.0):
        """The generator stops after its current frame."""
        end = time.time() + timeout
        while self.reg("traffic_status").read() & 0b100:
            if time.time() > end:
                raise TrafficError(f"{self.name}: the generator does not stop (PHY without a TX clock?).")

    def snapshot(self, timeout=1.0):
        self.reg("traffic_command").write(0b01)
        end = time.time() + timeout
        while (status := self.reg("traffic_status").read() & 0b11) != 0b11:
            if time.time() > end:
                side = "TX" if not status & 0b01 else "RX" # The command stays pending.
                raise TrafficError(f"{self.name}: no {side} clock (cable or module missing?).")
        return {f"{side}_{name}": self.reg(f"traffic_{side}_{name}").read()
            for side, names in self.counters.items() for name in names}

    def gap(self, lengths, rate):
        """Idle cycles between the frames for a rate in %, 0 for the line rate."""
        if rate >= 100:
            return 0
        length = sum(lengths)/2
        words  = 1 + sum((n + 7)//8 for n in range(lengths[0], lengths[1] + 1))/(lengths[1] - lengths[0] + 1)
        cycles = 8*(length + OVERHEAD)*self.clk_freq/(self.data_rate*rate/100)
        gap    = max(round(cycles - self.cycles_per_word*words), 0)
        if gap > GAP_MAX:
            raise TrafficError(f"Rate too low for {lengths[1]}-byte frames (gap over {GAP_MAX} cycles).")
        return gap

    def line_use(self, counters, side):
        """% of the line rate, preambles and smallest gaps included."""
        cycles = counters[f"{side}_cycles"]
        if not cycles:
            return 0.0
        nbits = 8*(counters[f"{side}_bytes"] + OVERHEAD*counters[f"{side}_frames"])
        return 100*nbits*self.clk_freq/cycles/self.data_rate

def difference(last, first):
    """Counts between two snapshots (the minimum and maximum are not counts)."""
    return {name: value if name.endswith(("_min", "_max")) else (value - first[name]) % 2**48
        for name, value in last.items()}

# Tests --------------------------------------------------------------------------------------------

def start(senders, receivers, lengths, rate):
    """receivers: the ports that do not give the frames to their host."""
    ports = list(dict.fromkeys(senders + receivers))
    for port in ports:
        port.enable(0, port in receivers)
    for port in senders:
        port.wait_sent()
        port.configure(lengths, port.gap(lengths, rate))
    for port in ports:
        port.sync()
    time.sleep(0.01) # Frames of the hosts on the line.
    for port in ports:
        port.clear()
    for port in ports: # All cleared before the first frame.
        port.sync()
    for port in senders:
        port.enable(1, port in receivers)

def stop(ports):
    for port in ports:
        port.enable(0, 1)
    for port in ports:
        port.wait_sent()
    time.sleep(0.01) # Frames on the line.

def give_back(ports):
    """Connect the ports to their host again, each one whatever happens to the others."""
    ok = True
    for port in ports:
        for attempt in range(2):
            try:
                port.enable(0, 0)
                if port.reg("traffic_control").read() == 0:
                    break
            except (AttributeError, OSError): # Timeouts too, and no socket after a failed open.
                pass
            if hasattr(port.bus, "open"): # litex_server: the connection can have been closed.
                try:
                    port.bus.close()
                    port.bus.open()
                except OSError:
                    pass
        else:
            print(f"{port.name}: not given back to its host, use the stop command.", file=sys.stderr)
            ok = False
    return ok

def run(paths, lengths, rate, duration):
    """Frames on each path (sender, receiver) for `duration` s. Results per path."""
    senders   = [a for a, _ in paths]
    ports     = list(dict.fromkeys(port for path in paths for port in path))
    start(senders, ports, lengths, rate)
    time.sleep(0.05)
    first = {port: port.snapshot() for port in ports}
    time.sleep(duration)
    last  = {port: port.snapshot() for port in ports}
    links = {port: port.link_up() for port in ports}
    stop(ports)
    total = {port: port.snapshot() for port in ports}
    results = []
    for a, b in paths:
        sent, received = total[a]["tx_frames"], total[b]["rx_frames"]
        results.append(dict(
            sender    = a,
            receiver  = b,
            lengths   = lengths,
            tx_use    = a.line_use(difference(last[a], first[a]), "tx"),
            rx_use    = b.line_use(difference(last[b], first[b]), "rx"),
            sent      = sent,
            received  = received,
            bad       = total[b]["rx_crc_errors"],
            lost      = max(sent - received - total[b]["rx_crc_errors"], 0),
            late      = total[b]["rx_late_frames"],
            others    = total[b]["rx_other_frames"],
            link_up   = links[b],
        ))
        results[-1]["ok"] = sent == received and sent > 0 and not any(
            results[-1][name] for name in ("bad", "late")) and links[b]
    return results

def show(result):
    low, high = result["lengths"]
    rate = result["rx_use"]*result["receiver"].data_rate/100/1e9
    line = (f"{low if low == high else f'{low}-{high}':>8}  {result['sender'].name} -> {result['receiver'].name}  "
        f"{result['tx_use']:6.2f} %  {result['rx_use']:6.2f} %  {rate:6.3f}  {result['sent']:>12}  {result['lost']:>9}  {result['bad']:>7}")
    notes = []
    if not result["link_up"]:
        notes.append("link down")
    if result["late"]:
        notes.append(f"{result['late']} late")
    if result["others"]: # E.g. from the host of the other end, just before the test.
        notes.append(f"{result['others']} other frames")
    print(line + ("  " if notes else "") + ", ".join(notes), flush=True)

def test(paths, args):
    print("  length  path    sent      received  Gb/s          frames       lost  bad FCS   (rates with preambles and gaps)")
    ok = True
    for lengths in args.length or LENGTHS:
        for result in run(paths, lengths, args.rate, args.time):
            show(result)
            ok &= result["ok"]
    return ok

def latency(a, b, args):
    """Round trips seen by each end: both see the same path."""
    ports = [a, b]
    start(ports, ports, (64, 64), 5)
    time.sleep(args.time)
    stop(ports)
    ok = True
    for port in ports:
        counters = port.snapshot()
        trips    = counters["tx_round_trips"]
        if not trips:
            print(f"{port.name}: no round trip measured (link down?)")
            ok = False
            continue
        print(f"{port.name}: round trip {counters['tx_round_trip_sum']/trips/256:.1f} ns on average, "
              f"{counters['tx_round_trip_min']/256:.1f} to {counters['tx_round_trip_max']/256:.1f} ns, {trips} frames")
    return ok

def status(ports):
    for port in ports:
        counters = port.snapshot()
        control  = port.reg("traffic_control").read()
        print(f"{port.name} (ethphy{port.port}, {port.data_rate/1e9:g} Gb/s): link {'up' if port.link_up() else 'down'}, "
              f"generator {'on' if control & 1 else 'off'}, received frames {'kept from' if control & 2 else 'given to'} the MAC")
        for name, value in counters.items():
            if name.startswith("tx_round_trip_"):
                value = f"{value/256:.1f} ns" if counters["tx_round_trips"] else "-"
            print(f"    {name:18s} {value}")

# Main ---------------------------------------------------------------------------------------------

def open_bus(name, csr_csv, buses):
    """One access per board, for its two ports."""
    if (name, csr_csv) not in buses:
        if name.isdigit():
            from litex import RemoteClient
            bus = RemoteClient(port=int(name), csr_csv=csr_csv, raise_on_timeout=True)
            bus.open()
        else:
            from tang_flash import PCIeBAR
            bus = PCIeBAR(name, csr_csv)
        buses[name, csr_csv] = bus
    return buses[name, csr_csv]

def parse_end(value):
    fields = value.split(",")
    if len(fields) != 3 or not fields[2].isdigit():
        raise argparse.ArgumentTypeError("BUS,CSR_CSV,PORT expected, e.g. 0000:01:00.0,build/tang/csr.csv,0")
    return fields[0], fields[1], int(fields[2])

def parse_length(value):
    low, _, high = value.partition("-")
    try:
        low, high = int(low), int(high or low)
    except ValueError:
        raise argparse.ArgumentTypeError("a length or MIN-MAX expected") from None
    if not LENGTH_MIN <= low <= high <= LENGTH_MAX:
        raise argparse.ArgumentTypeError(f"lengths from {LENGTH_MIN} to {LENGTH_MAX} bytes, with the FCS")
    return low, high

def parse_rate(value):
    value = float(value)
    if not 0 < value <= 100:
        raise argparse.ArgumentTypeError("a rate over 0 and up to 100 % expected")
    return value

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("command", nargs="?", default="test", choices=["test", "latency", "status", "start", "stop"])
    parser.add_argument("--a", required=True, type=parse_end,    metavar="BUS,CSR_CSV,PORT", help="First end.")
    parser.add_argument("--b", default=None,  type=parse_end,    metavar="BUS,CSR_CSV,PORT",
        help="Other end (not needed for status, start and stop).")
    parser.add_argument("--length", action="append", type=parse_length,
        help="Frame length with the FCS, or MIN-MAX; can be repeated (default: 64 to 1518 in 7 steps, then 64-1518).")
    parser.add_argument("--rate", default=100, type=parse_rate,  help="%% of the line rate (default: 100).")
    parser.add_argument("--time", default=5,   type=float,       help="Duration of each test in s (default: 5).")
    parser.add_argument("--direction", default="both", choices=["both", "ab", "ba"])
    args = parser.parse_args()
    if args.b is None and args.command in ["test", "latency"]:
        parser.error(f"{args.command}: --b is needed.")

    # Give the ports back to their host also when the tool is stopped, or its terminal closed.
    for name in ("SIGTERM", "SIGHUP"):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), lambda *_: sys.exit(1))
    buses, ports = {}, []
    try:
        for name, end in (("A", args.a), ("B", args.b)):
            if end is not None:
                ports.append(Port(open_bus(end[0], end[1], buses), end[2], name))
        if args.command == "status":
            status(ports)
            return 0
        if args.command == "start":
            start(ports, [], (args.length or [(1518, 1518)])[0], args.rate)
            return 0
        ok = False
        try:
            if args.command == "test":
                a, b = ports
                paths = {"both": [(a, b), (b, a)], "ab": [(a, b)], "ba": [(b, a)]}[args.direction]
                ok = test(paths, args)
            elif args.command == "latency":
                ok = latency(*ports, args)
            else:
                ok = True
        finally:
            ok &= give_back(ports)
        return 0 if ok else 1
    except (TrafficError, OSError) as e: # Timeouts too.
        print(f"Error: {e}", file=sys.stderr)
        return 1
    finally:
        for bus in buses.values():
            bus.close()

if __name__ == "__main__":
    sys.exit(main())
