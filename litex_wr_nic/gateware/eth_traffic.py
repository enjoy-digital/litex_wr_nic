#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Ethernet frame generator and checker at the PHY interface: FPGA to FPGA tests at line rate, without
the MAC, PCIe and the host.

add_traffic_tester(phy) puts an EthTrafficTester between a 64-bit LiteEth PHY and the MAC (before the
MAC is connected), as phy.traffic. Disabled, the frames of the MAC go through (a few cycles later).

- tx_enable: the PHY sends the generator's frames; the ones of the MAC are discarded.
- rx_enable: the received frames are not given to the MAC. The checker always runs: it also counts the
  frames of a normal link (rx_other_frames, rx_crc_errors).

Both only change between two frames.

Frames (64 to 1518 bytes with the FCS, a fixed length or all the lengths of a range in turn):

    0  destination 02:00:00:00:00:01, source 02:00:00:00:00:00
    12 EtherType 0x88b5 (IEEE 802 local experimental), magic 0x4c58
    16 sequence number (this field and the next ones: little endian)
    20 flags: bit 0: timestamp is exact, bit 1: the echo is there and exact
    24 timestamp: when the frame was given to the PHY
    28 echo: timestamp of a frame received from the other end
    32 echo delay: from the reception of that frame to this one's departure
    36 0
    40 PRBS31 from the sequence number, up to the FCS

The times are in 1/256 ns, 32-bit. Round trip = arrival - echo - echo delay: both clocks only measure
short times, they don't have to be synchronous. It covers the TX and RX of both PHYs and the cables.
Each arrival is seen with the resolution of the eth_tx clock (6.2 ns at 161 MHz): the average is
better than that. A timestamp is only exact when the generator was idle before the frame (no queue):
there is no round trip at full rate, some gap is needed (more than about 32 cycles).

The checker counts the frames of a generator with a good FCS (rx_frames), and the sequence numbers that
were skipped (rx_missing_frames): lost frames and the ones received with a bad FCS, if any.

The clocks (161 MHz with 64 bits on GW5 and Artix-7) need short paths: the generator is a pipeline
without stall before a small FIFO.
"""

from migen import *
from migen.genlib.cdc import MultiReg

from litex.gen import *

from litex.soc.interconnect import stream
from litex.soc.interconnect.csr import CSRConstant, CSRField, CSRStatus, CSRStorage

from liteeth.common import eth_phy_description, eth_preamble
from liteeth.mac.crc import LiteEthMACCRC32

from litex_wr_nic.gateware.mac_crc import (PipelinedCRC32, _apply, _crc, _remove_zeros_columns)
from litex_wr_nic.gateware.mac_pipelining import WideBuffer

# Constants ----------------------------------------------------------------------------------------

ETHERTYPE   = 0x88b5
MAGIC       = 0x4c58
DESTINATION = 0x020000000001
SOURCE      = 0x020000000000
LENGTH_MIN  = 64   # With the FCS.
LENGTH_MAX  = 1518

TIME_FRACTION = 8  # 1/256 ns.
TIME_BITS     = 32
TIME_EXTRA    = 8  # More fraction bits in the counters.
ECHO_BITS     = 22 # Older echoes (16 us) are not used: the clocks of both ends drift.

FIRST_PAYLOAD_WORD = 6 # Words after the preamble (0): 1 to 5 are the header.
MIN_WORDS          = LENGTH_MIN//8
FIFO_DEPTH         = 64
TX_LATENCY         = 14 # Cycles from the start of a frame to its preamble at the PHY (checked by the tests).

def _bytes(value, n):
    """n-byte big endian value as sent on the line, first byte in the LSBs."""
    return int.from_bytes(value.to_bytes(n, "big"), "little")

# Header word 2: end of the source address, EtherType, magic.
_word1 = _bytes(DESTINATION, 6) | ((_bytes(SOURCE, 6) & 0xffff) << 48)
_word2 = (_bytes(SOURCE, 6) >> 16) | (_bytes(ETHERTYPE, 2) << 32) | (_bytes(MAGIC, 2) << 48)

# PRBS31 -------------------------------------------------------------------------------------------

def _prbs31(nbits):
    """PRBS31 (x^31 + x^28 + 1): masks on the 31-bit state for its next nbits bits, and for the state
    after them."""
    state, output = [1 << i for i in range(31)], []
    for _ in range(nbits):
        bit    = state[30] ^ state[27]
        output.append(bit)
        state  = [bit] + state[:30]
    return output, state

def _masked_xor(masks, value):
    return Cat(*[Reduce("XOR", [value[i] for i in range(len(value)) if (mask >> i) & 1]) for mask in masks])

def prbs31_seed(sequence):
    """Never 0."""
    return Cat(sequence[:16], ~sequence[:15])

# Helpers ------------------------------------------------------------------------------------------

def _mask(nbytes):
    return 2**nbytes - 1

class _Toggle(LiteXModule):
    """Pulse `o` in the clock domain `cd` each time `i` (register of another one) changes. Not reset: a reset
    of one side would give a pulse."""
    def __init__(self, i, cd):
        self.o       = Signal()
        self.level   = level   = Signal()
        self.level_d = level_d = Signal(reset_less=True)
        self.specials += MultiReg(i, level, cd)
        sync  = getattr(self.sync, cd)
        sync += level_d.eq(level)
        self.comb += self.o.eq(level != level_d)

class _Command(LiteXModule):
    """Pulse `o` in the clock domain `cd` for a pulse of `i` (sys). `ready` (sys): it was given. A command
    waits for a stopped clock; the next ones are then the same one."""
    def __init__(self, i, cd):
        self.ready = Signal()
        level      = Signal()
        done       = Signal()
        self.toggle = toggle = _Toggle(level, cd)
        self.o      = toggle.o
        self.specials += MultiReg(toggle.level_d, done)
        self.comb += self.ready.eq(done == level)
        self.sync += If(i & self.ready, level.eq(~level))

class _Counters(LiteXModule):
    """CSRs with the values of counters of the clock domain `cd`, all taken at the same time, on `copy`.

    counters: {name: (signal, description)}. The CSRs are read once the command is done."""
    def __init__(self, cd, copy, counters):
        copies = []
        for name, (signal, description) in counters.items():
            value = Signal(len(signal), reset_less=True)
            csr   = CSRStatus(len(signal), name=name, description=description)
            setattr(self, name, csr)
            self.comb += csr.status.eq(value)
            copies.append(value.eq(signal))
        sync  = getattr(self.sync, cd)
        sync += If(copy, *copies)

# Frame Generator ----------------------------------------------------------------------------------

class EthTrafficGenerator(LiteXModule):
    """Frames with their preamble and FCS, whole ones without gaps (in sys, to rename).

    Pipeline: frame and word counters (0), kind of the word (1), word (2), CRC (3 to 5), CRC of the last word
    without its unused bytes (6 to 8), FCS at its place in the last words (9), output (10), FIFO.

    cycles_per_word: of the PHY, on average (rounded down). The FIFO takes the frames faster: the gap starts
    when the PHY is done with the frame.
    """
    def __init__(self, cycles_per_word=1):
        self.enable     = Signal()
        self.length_min = Signal(11, reset=LENGTH_MIN)
        self.length_max = Signal(11, reset=LENGTH_MIN)
        self.gap        = Signal(20) # Idle cycles between two frames.
        self.source     = stream.Endpoint(eth_phy_description(64))
        self.run        = Signal()   # Sending a frame to the pipeline.
        self.active     = Signal()   # Frames in the pipeline or the FIFO (one cycle after run).

        # Fields of the frame, taken at its start.
        self.start       = Signal()
        self.output_idle = Signal()          # Nothing left between the source and the PHY.
        self.timestamp   = Signal(TIME_BITS) # One cycle after start.
        self.echo        = Signal(TIME_BITS) # One cycle after start.
        self.echo_delay  = Signal(TIME_BITS) # Two cycles after start.
        self.echo_valid  = Signal()          # Three cycles after start.

        # # #

        stall = Signal() # FIFO half full.

        # Next frame: number of words, bytes of the last one, place of the FCS.
        length  = Signal(11, reset=LENGTH_MIN)
        rewind  = Signal()
        ndata   = Signal(11) # Without the FCS.
        params  = [
            ("nwords",  8), # After the preamble.
            ("last_be", 8),
            ("fcs_word", 8),
            ("fcs_byte", 3),
        ]
        next_frame, frame = Record(params), Record(params)
        self.sync += [
            rewind.eq((length >= self.length_max) | (length < self.length_min)),
            ndata.eq(length - 4),
            next_frame.nwords.eq((length + 7)[3:]),
            Case(length[:3], {n: next_frame.last_be.eq(_mask(n) if n else 0xff) for n in range(8)}),
            next_frame.fcs_word.eq(ndata[3:] + 1),
            next_frame.fcs_byte.eq(ndata[:3]),
        ]

        # 0: frames and words.
        run      = self.run
        word     = Signal(8)
        is_last  = Signal()
        wait     = Signal(22)
        waiting  = Signal() # wait is not 0.
        no_gap   = Signal()
        sequence = Signal(32, reset_less=True)
        number   = Signal(32) # Of this frame.
        valid    = Signal()
        idle     = Signal(4)  # Cycles without any word up to the PHY (15: also none in the pipeline).
        exact    = Signal()   # The timestamp of this frame is.
        flush    = Signal(4)  # Cycles for the last word to get to the FIFO.
        interval = Signal(22) # From a frame to the next one, when there is a gap (- 1).
        self.comb += [
            valid.eq(run & ~stall),
            self.start.eq(self.enable & ((~run & ~waiting) | (valid & is_last & no_gap))),
        ]
        fifo_valid = Signal()
        self.sync += [
            no_gap.eq(self.gap == 0),
            If(run | fifo_valid | ~self.output_idle,
                idle.eq(0),
            ).Elif(idle != 15,
                idle.eq(idle + 1),
            ),
            If(run, flush.eq(15)).Elif(flush != 0, flush.eq(flush - 1)),
            interval.eq(self.gap + cycles_per_word*next_frame.nwords + (cycles_per_word - 1)),
            wait.eq(wait - 1),
            If(wait == 1, waiting.eq(0)),
            If(valid,
                word.eq(word + 1),
                is_last.eq(word == frame.nwords - 1),
                If(is_last,
                    run.eq(0),
                ),
            ),
            If(self.start,
                run.eq(1),
                wait.eq(interval),
                waiting.eq(~no_gap),
                word.eq(0),
                is_last.eq(0),
                frame.eq(next_frame),
                number.eq(sequence),
                sequence.eq(sequence + 1),
                exact.eq(idle == 15),
                length.eq(length + 1),
                If(rewind, length.eq(self.length_min)),
            ),
            If(~self.enable & ~run, length.eq(self.length_min)),
        ]

        # 1: kind of the word.
        def stage(previous):
            regs = {name: Signal(len(signal)) for name, signal in previous.items()}
            self.sync += [regs[name].eq(signal) for name, signal in previous.items()]
            return regs
        in_fcs = Signal() # Word with the first bytes of the FCS.
        self.comb += in_fcs.eq(word == frame.fcs_word)
        after_fcs = Signal()
        preamble  = Signal()
        self.comb += preamble.eq(word == 0)
        be      = Signal(8)
        data_be = Signal(8)
        self.comb += [
            be.eq(0xff),
            If(is_last, be.eq(frame.last_be)),
            data_be.eq(0xff),
            If(in_fcs, Case(frame.fcs_byte, {n: data_be.eq(_mask(n)) for n in range(8)})),
            If(after_fcs, data_be.eq(0)),
        ]
        self.sync += If(valid, after_fcs.eq(in_fcs & ~is_last))
        s1 = stage(dict(
            valid    = valid,
            preamble = preamble,
            last     = is_last,
            be       = be,
            data_be  = data_be,
            fcs      = in_fcs,
            fcs_more = after_fcs,
            # Last word with data: before the one of the FCS when the FCS is at its start.
            data_last = Mux(frame.fcs_byte == 0, word == frame.fcs_word - 1, in_fcs),
            fcs_byte = frame.fcs_byte,
        ))
        header  = Signal(FIRST_PAYLOAD_WORD) # One bit per word.
        payload = Signal()
        self.sync += [
            [header[n].eq(word == n) for n in range(FIRST_PAYLOAD_WORD)],
            payload.eq(word >= FIRST_PAYLOAD_WORD),
        ]
        prbs             = Signal(31)
        output, next_prbs = _prbs31(64)
        self.sync += If(s1["valid"],
            If(s1["preamble"],
                prbs.eq(prbs31_seed(number)),
            ).Elif(payload,
                prbs.eq(_masked_xor(next_prbs, prbs)),
            )
        )

        # 2: word.
        data  = Signal(64)
        flags = Signal(32)
        self.comb += flags.eq(Cat(exact, exact & self.echo_valid))
        words = [
            C(eth_preamble, 64),
            C(_word1, 64),
            C(_word2, 64),
            Cat(number, flags),
            Cat(self.timestamp, self.echo),
            Cat(self.echo_delay, C(0, 32)),
        ]
        self.sync += data.eq(Reduce("OR",
            [Replicate(header[n], 64) & w for n, w in enumerate(words)] +
            [Replicate(payload, 64) & _masked_xor(output, prbs)]))
        control = [stage(s1)]

        # 3 to 5: CRC.
        self.crc = crc = PipelinedCRC32()
        self.comb += [
            crc.ce.eq(1),
            crc.valid.eq(control[0]["valid"] & ~control[0]["preamble"] & (control[0]["data_be"] != 0)),
            crc.data.eq(data),
            crc.be.eq(control[0]["data_be"]),
            crc.last.eq(control[0]["data_last"]),
        ]
        for _ in range(7):
            control.append(stage(control[-1]))
        datas = [None, crc.data1]
        for _ in range(6):
            data_d = Signal(64, reset_less=True)
            self.sync += data_d.eq(datas[-1])
            datas.append(data_d)

        # 6 to 8: without the unused bytes (8 - fcs_byte, or 0) of the last word, 4 then 2 then 1. Kept
        # until the next frame.
        value    = Signal(32)
        unused   = Signal(3)
        fcs_byte = Signal(3)
        self.comb += value.eq(crc.crc)
        latch    = control[3]["valid"] & control[3]["data_last"]
        value4, value2, value1 = Signal(32), Signal(32), Signal(32)
        self.comb += unused.eq(-control[3]["fcs_byte"])
        unused_r = Signal(3)
        self.sync += [
            If(latch,
                value4.eq(Mux(unused[2], _apply(_remove_zeros_columns(4), value), value)),
                unused_r.eq(unused),
                fcs_byte.eq(control[3]["fcs_byte"]),
            ),
            value2.eq(Mux(unused_r[1], _apply(_remove_zeros_columns(2), value4), value4)),
            value1.eq(Mux(unused_r[0], _apply(_remove_zeros_columns(1), value2), value2)),
        ]

        # 9: FCS at its place in two words.
        fcs    = Signal(32)
        placed = Signal(128)
        self.comb += fcs.eq(value1[::-1] ^ LiteEthMACCRC32.init)
        self.sync += Case(fcs_byte, {n: placed.eq(Cat(C(0, 8*n), fcs) if n else fcs) for n in range(8)})

        # 10: output.
        out = stage({name: control[7][name] for name in ("valid", "last", "be")})
        out_data = Signal(64, reset_less=True)
        self.sync += out_data.eq(datas[7] |
            (Replicate(control[7]["fcs"],      64) & placed[:64]) |
            (Replicate(control[7]["fcs_more"], 64) & placed[64:]))

        # FIFO: the frames then come out without gaps, whatever the PHY does.
        mem     = Memory(64 + 8 + 1, FIFO_DEPTH)
        wr_port = mem.get_port(write_capable=True)
        rd_port = mem.get_port(has_re=True)
        self.specials += mem, wr_port, rd_port
        bits    = log2_int(FIFO_DEPTH)
        wr_ptr, rd_ptr, level = Signal(bits + 1), Signal(bits + 1), Signal(bits + 1)
        fetch   = Signal()
        first   = Signal(reset=1)
        source  = self.source
        self.comb += [
            wr_port.adr.eq(wr_ptr[:bits]),
            wr_port.dat_w.eq(Cat(out_data, out["be"], out["last"])),
            wr_port.we.eq(out["valid"]),
            fetch.eq((rd_ptr != wr_ptr) & (~source.valid | source.ready)),
            rd_port.adr.eq(rd_ptr[:bits]),
            rd_port.re.eq(fetch),
            Cat(source.data, source.be, source.last).eq(rd_port.dat_r),
            source.first.eq(first),
            fifo_valid.eq(source.valid | (rd_ptr != wr_ptr)),
        ]
        self.sync += [
            If(out["valid"], wr_ptr.eq(wr_ptr + 1)),
            If(fetch,
                rd_ptr.eq(rd_ptr + 1),
                source.valid.eq(1),
            ).Elif(source.ready,
                source.valid.eq(0),
            ),
            If(source.valid & source.ready, first.eq(source.last)),
            level.eq(wr_ptr - rd_ptr),
            stall.eq(level[bits - 1:] != 0),
            self.active.eq(run | (flush != 0) | fifo_valid),
        ]

# Frame Checker ------------------------------------------------------------------------------------

class EthTrafficChecker(LiteXModule):
    """Counts the received frames (in sys, to rename): valid words at the input, always taken."""
    def __init__(self):
        self.valid = Signal()
        self.data  = Signal(64)
        self.be    = Signal(8)
        self.last  = Signal()
        self.error = Signal(8)
        self.first = Signal() # Preamble.

        self.clear   = Signal()
        self.frames  = Signal(48, reset_less=True)
        self.bytes   = Signal(48, reset_less=True)
        self.missing = Signal(48, reset_less=True)
        self.late    = Signal(32, reset_less=True)
        self.errors  = Signal(32, reset_less=True)
        self.others  = Signal(32, reset_less=True)

        # Result of a frame: pulse, then the fields up to the next one. Not for a fragment (less than 8 words
        # after the preamble): a pulse after its last word instead.
        self.fragment   = Signal()
        self.whole      = Signal() # Same cycle for the other frames.
        self.done       = Signal()
        self.good       = Signal() # Frame of a generator, good FCS.
        self.flags      = Signal(2)
        self.timestamp  = Signal(TIME_BITS)
        self.echo       = Signal(TIME_BITS)
        self.echo_delay = Signal(TIME_BITS)

        # # #

        # Header fields. The next frame can start in the cycle after the last word: they are copied then. A
        # copy is used for 7 cycles: fragments, which can be closer to the frame before, do not make one.
        position = Signal(MIN_WORDS + 1) # Of the word, one bit each: 1 to 8, then stays at 8.
        is_test  = Signal()
        fields   = [("number", 32), ("flags", 2), ("timestamp", TIME_BITS), ("echo", TIME_BITS), ("echo_delay", TIME_BITS)]
        header   = Record(fields)
        held     = Record(fields)
        held_test = Signal()
        self.sync += [
            If(self.valid,
                position.eq(Cat(0, 0, position[1:-2], position[-1] | position[-2])),
                If(self.first, position.eq(0b10)),
                If(position[2], is_test.eq(self.data[32:] == (_word2 >> 32))),
                If(position[3], Cat(header.number, header.flags).eq(self.data)),
                If(position[4], Cat(header.timestamp, header.echo).eq(self.data)),
                If(position[5], header.echo_delay.eq(self.data)),
            ),
        ]

        # CRC, as in PipelinedCRC32Checker.
        ndelays  = 5
        self.crc = crc = PipelinedCRC32()
        self.comb += [
            crc.ce.eq(1),
            crc.valid.eq(self.valid & ~self.first),
            crc.data.eq(self.data),
            crc.be.eq(self.be),
            crc.last.eq(self.last),
        ]
        end = self.valid & self.last
        self.sync += [
            self.whole.eq(   end &  (position[-1] & ~self.first)),
            self.fragment.eq(end & ~(position[-1] & ~self.first)),
        ]
        last, bes = [end & position[-1] & ~self.first], [self.be]
        for _ in range(ndelays):
            last_d, be_d = Signal(), Signal(8)
            self.sync += [last_d.eq(last[-1]), be_d.eq(bes[-1])]
            last.append(last_d)
            bes.append(be_d)
        self.sync += If(last[1],
            held.eq(header),
            held_test.eq(is_test),
        )
        differs = Signal(8)
        bad_fcs = Signal()
        self.sync += [
            [differs[n - 1].eq(crc.crc != _crc(8*(8 - n), LiteEthMACCRC32.check, 0)) for n in range(1, 9)],
            bad_fcs.eq(Cat(*[differs[n - 1] & bes[4][n - 1] & (~bes[4][n] if n < 8 else 1) for n in range(1, 9)]) != 0),
        ]
        # Words with errors from the PHY.
        phy_error, frame_error, held_error = Signal(), Signal(), Signal()
        first_d = Signal()
        self.sync += [
            phy_error.eq(self.valid & ((self.error & self.be) != 0)),
            first_d.eq(self.valid & self.first),
            If(first_d, frame_error.eq(phy_error)).Elif(phy_error, frame_error.eq(1)),
            If(last[2], held_error.eq(frame_error)),
        ]

        # Length, with the FCS.
        nbytes      = Signal(4)
        length      = Signal(11)
        held_length = Signal(11)
        held_short  = Signal()
        self.sync += [
            nbytes.eq(0),
            If(self.valid & ~self.first,
                Case(self.be, {**{_mask(n): nbytes.eq(n) for n in range(1, 8)}, "default": nbytes.eq(8)})),
            If(first_d, length.eq(0)).Else(length.eq(length + nbytes)),
            If(last[2], held_length.eq(length)),
            held_short.eq(held_length < LENGTH_MIN),
        ]

        # Result.
        good, bad, other = Signal(), Signal(2), Signal()
        end_bad = bad_fcs | held_error | held_short
        self.sync += [
            good.eq(last[5] & ~end_bad &  held_test),
            other.eq(last[5] & ~end_bad & ~held_test),
            bad.eq((last[5] & end_bad) + self.fragment), # Can be two frames.
            self.done.eq(last[5]),
        ]
        self.comb += [
            self.good.eq(good),
            self.flags.eq(held.flags),
            self.timestamp.eq(held.timestamp),
            self.echo.eq(held.echo),
            self.echo_delay.eq(held.echo_delay),
        ]

        # Sequence numbers.
        synced   = Signal(reset_less=True)     # A first frame was received. Not reset: the frames lost with
        expected = Signal(32, reset_less=True) # the link are counted once it is back.
        skipped  = Signal(32)
        good_d   = Signal()
        self.sync += [
            skipped.eq(held.number - expected),
            good_d.eq(good),
            If(good_d & (~synced | ~skipped[31]), expected.eq(held.number + 1)),
        ]

        # Counters.
        self.sync += [
            If(good,
                self.frames.eq(self.frames + 1),
                self.bytes.eq(self.bytes + held_length),
            ),
            self.errors.eq(self.errors + bad),
            If(other, self.others.eq(self.others + 1)),
            If(good_d,
                synced.eq(1),
                If(synced,
                    If(skipped[31],
                        self.late.eq(self.late + 1),
                    ).Else(
                        self.missing.eq(self.missing + skipped),
                    )
                )
            ),
            If(self.clear,
                synced.eq(0),
                *[counter.eq(0) for counter in (self.frames, self.bytes, self.missing, self.late, self.errors, self.others)]
            )
        ]

# Traffic Tester -----------------------------------------------------------------------------------

class EthTrafficTester(LiteXModule):
    """Generator, checker and round trip measurement of a port, with their CSRs (see the module description).

    mac_sink/mac_source replace the endpoints of the PHY for the MAC. Clock domains: eth_tx and eth_rx of
    the PHY."""
    def __init__(self, phy_sink, phy_source, tx_clk_freq, data_rate):
        layout = eth_phy_description(64)
        self.mac_sink   = mac_sink   = stream.Endpoint(layout)
        self.mac_source = mac_source = stream.Endpoint(layout)

        self.tx_clk_freq = CSRConstant(int(tx_clk_freq))
        self.data_rate   = CSRConstant(int(data_rate/1e6)) # Mb/s.

        self.control = CSRStorage(fields=[
            CSRField("tx_enable", description="Send the generator's frames instead of the MAC's (which are discarded)."),
            CSRField("rx_enable", description="Do not give the received frames to the MAC."),
        ])
        self.command = CSRStorage(fields=[
            CSRField("snapshot", pulse=True, description="Copy the counters to the CSRs: they are valid once ``status`` tells it."),
            CSRField("clear",    pulse=True, description="Clear the counters, take the next sequence number as the first one."),
        ])
        self.length = CSRStorage(fields=[
            CSRField("min", size=11, offset=0,  reset=LENGTH_MAX, description="Bytes per frame with the FCS (64 to 1518), first one."),
            CSRField("max", size=11, offset=16, reset=LENGTH_MAX, description="Last one: one byte more in each frame, then ``min`` again."),
        ], description="Frame length, to change with ``tx_enable`` off.")
        self.gap = CSRStorage(20, description="Idle eth_tx cycles between two frames given to the PHY "
            "(which keeps its own minimum); 0: no idle cycle. To change with ``tx_enable`` off.")
        self.status = CSRStatus(fields=[
            CSRField("tx_ready",  description="Commands done for the TX and round trip counters."),
            CSRField("rx_ready",  description="Commands done for the RX counters (needs a received clock)."),
            CSRField("tx_active", description="The generator still has frames to send."),
        ])

        # # #

        def to_domain(signal, cd, **kwargs):
            synced = Signal(len(signal))
            self.specials += MultiReg(signal, synced, cd, **kwargs)
            return synced

        self.snapshot_tx = snapshot_tx = _Command(self.command.fields.snapshot, "eth_tx")
        self.snapshot_rx = snapshot_rx = _Command(self.command.fields.snapshot, "eth_rx")
        self.clear_tx    = clear_tx    = _Command(self.command.fields.clear,    "eth_tx")
        self.clear_rx    = clear_rx    = _Command(self.command.fields.clear,    "eth_rx")
        self.comb += [
            self.status.fields.tx_ready.eq(snapshot_tx.ready & clear_tx.ready),
            self.status.fields.rx_ready.eq(snapshot_rx.ready & clear_rx.ready),
        ]

        # TX ---------------------------------------------------------------------------------------
        tx_enable = to_domain(self.control.fields.tx_enable, "eth_tx")
        # In range whatever is written: the generator needs 8 words or more per frame.
        length_min, length_max = Signal(11, reset=LENGTH_MAX), Signal(11, reset=LENGTH_MAX)
        def clamp(value):
            return Mux(value < LENGTH_MIN, LENGTH_MIN, Mux(value > LENGTH_MAX, LENGTH_MAX, value))
        self.sync += [
            length_min.eq(clamp(self.length.fields.min)),
            length_max.eq(clamp(self.length.fields.max)),
        ]
        self.generator = generator = ClockDomainsRenamer("eth_tx")(EthTrafficGenerator(
            cycles_per_word = int(tx_clk_freq*64/data_rate)))
        self.specials += MultiReg(generator.active, self.status.fields.tx_active)

        # Between two frames, the MAC or the generator. The buffer cuts the ready path from the PHY.
        self.tx_buffer = tx_buffer = ClockDomainsRenamer("eth_tx")(WideBuffer(layout))
        mac_in_frame = Signal()
        mac_between  = Signal()
        select       = Signal()
        self.comb += [
            generator.length_min.eq(to_domain(length_min, "eth_tx")),
            generator.length_max.eq(to_domain(length_max, "eth_tx")),
            generator.gap.eq(to_domain(self.gap.storage, "eth_tx")),
            generator.enable.eq(tx_enable & select),
            generator.output_idle.eq(~tx_buffer.source.valid),
            mac_between.eq(~mac_in_frame),
            If(mac_sink.valid & mac_sink.ready, mac_between.eq(mac_sink.last)),
            If(select,
                generator.source.connect(tx_buffer.sink),
                mac_sink.ready.eq(1), # Discarded.
            ).Else(
                mac_sink.connect(tx_buffer.sink),
            ),
            tx_buffer.source.connect(phy_sink),
        ]
        self.sync.eth_tx += [
            mac_in_frame.eq(~mac_between),
            If(mac_between,
                If(tx_enable,
                    select.eq(1),
                ).Elif(~generator.run & ~generator.active,
                    select.eq(0),
                )
            )
        ]

        # Counters of the frames sent.
        tx_frames = Signal(48, reset_less=True)
        tx_bytes  = Signal(48, reset_less=True)
        tx_cycles = Signal(48, reset_less=True)
        sent      = Signal()
        nbytes    = Signal(4)
        source    = generator.source
        self.sync.eth_tx += [
            sent.eq(source.valid & source.ready & source.last),
            nbytes.eq(0),
            If(source.valid & source.ready & ~source.first,
                Case(source.be, {**{_mask(n): nbytes.eq(n) for n in range(1, 8)}, "default": nbytes.eq(8)})),
            tx_cycles.eq(tx_cycles + 1),
            tx_frames.eq(tx_frames + sent),
            tx_bytes.eq(tx_bytes + nbytes),
            If(clear_tx.o, tx_cycles.eq(0), tx_frames.eq(0), tx_bytes.eq(0)),
        ]

        # RX ---------------------------------------------------------------------------------------
        # The packet drop FIFO of the MAC takes all the words.
        rx_enable   = to_domain(self.control.fields.rx_enable, "eth_rx")
        self.checker = checker = ClockDomainsRenamer("eth_rx")(EthTrafficChecker())
        first    = Signal(reset=1)
        block    = Signal()
        rx_cycles = Signal(48, reset_less=True)
        self.comb += [
            phy_source.ready.eq(1),
            mac_source.data.eq(checker.data),
            mac_source.be.eq(checker.be),
            mac_source.last.eq(checker.last),
            mac_source.error.eq(checker.error),
            checker.clear.eq(clear_rx.o),
        ]
        self.sync.eth_rx += [
            checker.valid.eq(phy_source.valid),
            checker.data.eq(phy_source.data),
            checker.be.eq(phy_source.be),
            checker.last.eq(phy_source.last),
            checker.error.eq(phy_source.error),
            checker.first.eq(first),
            mac_source.valid.eq(phy_source.valid & ~block),
            mac_source.first.eq(phy_source.first),
            If(phy_source.valid, first.eq(phy_source.last)),
            If(Mux(phy_source.valid, phy_source.last, first), block.eq(rx_enable)),
            rx_cycles.eq(rx_cycles + 1),
            If(clear_rx.o, rx_cycles.eq(0)),
        ]

        # Round Trip -------------------------------------------------------------------------------
        # Clocks (eth_tx): start of a frame, with its latency up to the PHY; arrival of a frame, with the
        # latency of its event: 2 cycles of eth_rx, 1.5 cycles of eth_tx on average.
        step  = int(round(1e9/tx_clk_freq*2**(TIME_FRACTION + TIME_EXTRA)))
        nbits = TIME_BITS + TIME_EXTRA
        departure = Signal(nbits, reset=TX_LATENCY*step,             reset_less=True)
        arrival   = Signal(nbits, reset=2**nbits - round(3.5*step), reset_less=True)
        self.sync.eth_tx += [
            departure.eq(departure + step),
            arrival.eq(arrival + step),
        ]

        # One received frame at a time: its arrival, its fields once it is checked, then the next one.
        arrived, checked = Signal(), Signal() # Level changes.
        measured         = Signal()           # This frame,
        held_measured    = Signal()           # the one being checked.
        busy             = Signal()
        sample  = Record([("good", 1), ("flags", 2), ("timestamp", TIME_BITS), ("echo", TIME_BITS), ("echo_delay", TIME_BITS)])
        taken   = Signal(reset_less=True)     # eth_tx: last `checked` it is done with.
        taken_rx = to_domain(taken, "eth_rx")
        waiting = Signal()                    # For taken.
        self.sync.eth_rx += [
            If(checker.whole, held_measured.eq(measured)),
            If(checker.valid & checker.first,
                measured.eq(~busy),
                If(~busy,
                    busy.eq(1),
                    arrived.eq(~arrived),
                )
            ),
            If((checker.done & held_measured) | (checker.fragment & measured),
                held_measured.eq(0),
                sample.good.eq(checker.done & held_measured & checker.good),
                sample.flags.eq(checker.flags),
                sample.timestamp.eq(checker.timestamp),
                sample.echo.eq(checker.echo),
                sample.echo_delay.eq(checker.echo_delay),
                checked.eq(~checked),
                waiting.eq(1),
            ).Elif(waiting & (taken_rx == checked),
                waiting.eq(0),
                busy.eq(0),
            ),
        ]
        self.arrived_tx = arrived_tx = _Toggle(arrived, "eth_tx")
        self.checked_tx = checked_tx = _Toggle(checked, "eth_tx")

        # eth_tx: the fields are stable from checked to taken.
        steps      = Signal(6, reset_less=True) # The checker waits for taken, also after a reset of eth_tx.
        arrival_r  = Signal(TIME_BITS, reset_less=True)
        rx         = Record(sample.layout, reset_less=True)
        echo_have  = Signal()
        echo       = Signal(TIME_BITS)
        echo_time  = Signal(TIME_BITS) # Its arrival.
        since_echo = Signal(TIME_BITS)
        trip       = Signal(TIME_BITS)
        trip_ok    = Signal()
        below, above = Signal(), Signal()
        trips      = Signal(32, reset_less=True)
        trip_min   = Signal(24, reset_less=True, reset=2**24 - 1)
        trip_max   = Signal(24, reset_less=True)
        trip_sum   = Signal(56, reset_less=True)
        echo_old   = Signal()
        self.sync.eth_tx += [
            If(echo_old, echo_have.eq(0)),
            steps.eq(Cat(checked_tx.o, steps[:-1])),
            If(arrived_tx.o, arrival_r.eq(arrival[TIME_EXTRA:])),
            If(checked_tx.o, rx.eq(sample)),
            # A frame to echo.
            If(steps[0] & rx.good & rx.flags[0],
                echo_have.eq(1),
                echo.eq(rx.timestamp),
                echo_time.eq(arrival_r),
            ),
            # An echo.
            since_echo.eq(arrival_r - rx.echo),
            trip.eq(since_echo - rx.echo_delay),
            trip_ok.eq(rx.good & rx.flags[1] & (trip[24:] == 0)),
            below.eq(trip[:24] < trip_min),
            above.eq(trip[:24] > trip_max),
            If(steps[4] & trip_ok,
                trips.eq(trips + 1),
                trip_sum.eq(trip_sum + trip[:24]),
                If(below, trip_min.eq(trip[:24])),
                If(above, trip_max.eq(trip[:24])),
            ),
            If(steps[5], taken.eq(checked_tx.level_d)),
            If(clear_tx.o, trips.eq(0), trip_sum.eq(0), trip_min.eq(2**24 - 1), trip_max.eq(0),
                echo_have.eq(0)), # Can be older than the times count.
        ]

        # Fields of the frames sent. The echo and its arrival are taken together.
        frame_echo_have = Signal()
        frame_echo_time = Signal(TIME_BITS)
        start_d         = Signal(4)
        self.sync.eth_tx += [
            start_d.eq(Cat(generator.start, start_d[:-1])),
            If(generator.start,
                generator.timestamp.eq(departure[TIME_EXTRA:]),
                generator.echo.eq(echo),
                frame_echo_have.eq(echo_have),
                frame_echo_time.eq(echo_time),
            ),
            generator.echo_delay.eq(generator.timestamp - frame_echo_time),
            generator.echo_valid.eq(frame_echo_have & (generator.echo_delay[ECHO_BITS:] == 0)),
            # Before the time comes back to the same value (16 ms).
            echo_old.eq(start_d[3] & frame_echo_have & ~generator.echo_valid),
        ]

        # Counters ---------------------------------------------------------------------------------
        self.tx = _Counters("eth_tx", snapshot_tx.o, {
            "frames"          : (tx_frames, "Frames sent."),
            "bytes"           : (tx_bytes,  "Bytes sent, FCS included, without the preambles."),
            "cycles"          : (tx_cycles, "eth_tx cycles."),
            "round_trips"     : (trips,     "Round trips measured."),
            "round_trip_min"  : (trip_min,  "Shortest one, 1/256 ns."),
            "round_trip_max"  : (trip_max,  "Longest one, 1/256 ns."),
            "round_trip_sum"  : (trip_sum,  "Sum, 1/256 ns."),
        })
        self.rx = _Counters("eth_rx", snapshot_rx.o, {
            "frames"          : (checker.frames,  "Frames of a generator received with a good FCS."),
            "bytes"           : (checker.bytes,   "Their bytes, FCS included, without the preambles."),
            "cycles"          : (rx_cycles,       "eth_rx cycles."),
            "missing_frames"  : (checker.missing, "Sequence numbers skipped: frames lost or received with a bad FCS."),
            "late_frames"     : (checker.late,    "Frames with a sequence number lower than expected (all of them after a restart of the other end, up to a clear)."),
            "crc_errors"      : (checker.errors,  "Frames (all of them) with a bad FCS, a PHY error or too short."),
            "other_frames"    : (checker.others,  "Good frames that are not from a generator."),
        })

def check_traffic_tester(phy_cls):
    """Raise a ValueError when the PHY can't have a traffic tester."""
    if getattr(phy_cls, "dw", None) != 64:
        raise ValueError("--with-traffic-tester: only with the 64-bit PHYs (5gbaser, 10gbaser).")

def add_traffic_tester_argument(parser):
    parser.add_argument("--with-traffic-tester", action="store_true",
        help="Ethernet frame generator and checker at the 5gbaser/10gbaser PHYs, for FPGA to FPGA tests at line "
             "rate without PCIe and the host (tools/eth_traffic.py).")

def add_traffic_tester(phy):
    """Put an EthTrafficTester between a PHY and the MAC (not connected yet), as phy.traffic."""
    check_traffic_tester(phy)
    phy.traffic = traffic = EthTrafficTester(phy.sink, phy.source,
        tx_clk_freq = phy.tx_clk_freq,
        data_rate   = phy.linerate*64/66,
    )
    phy.sink, phy.source = traffic.mac_sink, traffic.mac_source
