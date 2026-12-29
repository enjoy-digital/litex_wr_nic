#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Pipelined 64-bit versions of LiteEth's MAC CRC32 inserter and checker, for slow fabrics.

LiteEth computes the CRC of the last word in one cycle: 8 engines (one per number of bytes), a mux,
then the CRC goes in the data. Here only one 64-bit engine is used, on words whose unused bytes are
0: this only changes the CRC of the last word by a known linear function (one per number of unused
bytes), applied in a later stage. The CRC of each word is itself in two stages: the data part, then the
part with feedback (the previous CRC)."""

from migen import *

from litex.gen import *

from liteeth.common import eth_phy_description
from liteeth.mac.crc import LiteEthMACCRC32, crc_calc

# Helpers ------------------------------------------------------------------------------------------

_width, _polynom, _init = LiteEthMACCRC32.width, LiteEthMACCRC32.polynom, LiteEthMACCRC32.init

def _crc(nbits, state, data):
    return crc_calc(nbits, _width, _polynom, state, data)

def _apply(columns, value):
    """Linear function as logic: columns[i] is its result for bit i of value."""
    return Cat(*[Reduce("XOR", [value[i] for i, c in enumerate(columns) if (c >> n) & 1] or [C(0, 1)])
        for n in range(_width)])

def _inverse(columns):
    """Inverse of a linear function on _width bits (Gauss-Jordan)."""
    rows = [(c, 1 << i) for i, c in enumerate(columns)]
    for n in range(_width):
        pivot = next(i for i in range(n, _width) if (rows[i][0] >> n) & 1)
        rows[n], rows[pivot] = rows[pivot], rows[n]
        for i in range(_width):
            if i != n and (rows[i][0] >> n) & 1:
                rows[i] = (rows[i][0] ^ rows[n][0], rows[i][1] ^ rows[n][1])
    return [row[1] for row in rows]

# CRC of a word: data part and previous CRC part.
_data_columns  = [_crc(64, 0, 1 << i) for i in range(64)]
_state_columns = [_crc(64, 1 << i, 0) for i in range(_width)]

def _remove_zeros_columns(nbytes):
    """Inverse of the CRC of nbytes null bytes."""
    return _inverse([_crc(8*nbytes, 1 << i, 0) for i in range(_width)]) if nbytes else [1 << i for i in range(_width)]

# Pipelined CRC32 ----------------------------------------------------------------------------------

class PipelinedCRC32(LiteXModule):
    """CRC of frames, null bytes in the last word included: ``crc`` is the CRC up to the word given 3
    enabled cycles before."""
    def __init__(self):
        self.ce    = Signal()
        self.valid = Signal()
        self.data  = Signal(64)
        self.be    = Signal(8)
        self.last  = Signal()
        self.crc   = Signal(_width)
        # Input after the first stage (unused bytes cleared).
        self.data1 = data1 = Signal(64)

        # # #

        first           = Signal(reset=1)
        valid1, valid2  = Signal(), Signal()
        first1          = Signal()
        last1, last2    = Signal(), Signal()
        part            = Signal(_width)
        state, crc_next = Signal(_width), Signal(_width)
        self.comb += crc_next.eq(_apply(_state_columns, state) ^ part)
        self.sync += If(self.ce,
            # Input.
            valid1.eq(self.valid),
            first1.eq(first),
            last1.eq(self.last),
            [data1[8*n:8*(n + 1)].eq(self.data[8*n:8*(n + 1)] & Replicate(self.be[n], 8)) for n in range(8)],
            If(self.valid, first.eq(self.last)),
            # Data part: a CRC from _init is a CRC from 0 with the first 32 bits inverted.
            valid2.eq(valid1),
            last2.eq(last1),
            part.eq(_apply(_data_columns, data1) ^ (Replicate(first1, _width) & C(_crc(64, _init, 0), _width))),
            # Feedback.
            If(valid2,
                self.crc.eq(crc_next),
                state.eq(crc_next),
                If(last2, state.eq(0)),
            )
        )

class _Delay(LiteXModule):
    """Signals of a stage delayed by up to n enabled cycles: stage(i) is after i cycles."""
    def __init__(self, ce, n, **signals):
        self.stages = [signals]
        for _ in range(n):
            previous = self.stages[-1]
            stage    = {name: Signal(len(signal), name=name) for name, signal in previous.items()}
            self.sync += If(ce, *[stage[name].eq(previous[name]) for name in stage])
            self.stages.append(stage)

# CRC32 Inserter -----------------------------------------------------------------------------------

class PipelinedCRC32Inserter(LiteXModule):
    """LiteEthMACCRC32Inserter (64-bit): same frames, without the cycle it needs between them."""
    def __init__(self, sink, source):
        ce   = Signal()
        tail = Signal()  # Word added for the end of the CRC.
        be   = Signal(8) # Of the last word, kept for the added one.
        self.comb += [
            ce.eq(~source.valid | source.ready),
            sink.ready.eq(ce & ~tail),
            be.eq(sink.be),
        ]
        be_r = Signal(8)
        self.sync += If(ce,
            tail.eq(sink.valid & sink.last & sink.be[4] & ~tail),
            be_r.eq(be),
        )
        self.comb += If(tail, be.eq(be_r))

        self.crc = crc = PipelinedCRC32()
        self.comb += [
            crc.ce.eq(ce),
            crc.valid.eq(sink.valid & ~tail),
            crc.data.eq(sink.data),
            crc.be.eq(sink.be),
            crc.last.eq(sink.last),
        ]
        self.control = control = _Delay(ce, 4,
            valid = sink.valid | tail,
            last  = sink.valid & sink.last & ~tail,
            tail  = tail,
            be    = be,
        )
        self.data = data = _Delay(ce, 3, data=crc.data1)

        # CRC of the last word, without its unused bytes.
        value = Signal(_width)
        crc3, crc4 = control.stages[3], control.stages[4]
        self.sync += If(ce & crc3["last"],
            [If(crc3["be"][n - 1] & (~crc3["be"][n] if n < 8 else 1),
                value.eq(_apply(_remove_zeros_columns(8 - n), crc.crc)[::-1] ^ _init))
            for n in range(1, 9)]
        )

        # Output.
        self.sync += If(ce,
            source.valid.eq(crc4["valid"]),
            source.last.eq(crc4["tail"] | (crc4["last"] & ~crc4["be"][4])),
            source.data.eq(data.stages[3]["data"]),
            source.be.eq(0xff),
            If(crc4["last"],
                [If(crc4["be"][n - 1] & (~crc4["be"][n] if n < 8 else 1),
                    source.data.eq(Cat(data.stages[3]["data"][:8*n], value)[:64])) for n in range(1, 9)],
                source.be.eq(Cat(C(0xf, 4), crc4["be"][:4])),
            ),
            If(crc4["tail"],
                [If(crc4["be"][n - 1] & (~crc4["be"][n] if n < 8 else 1),
                    source.data.eq(value[8*(8 - n):])) for n in range(5, 9)],
                source.be.eq(crc4["be"][4:]),
            ),
        )

# CRC32 Checker ------------------------------------------------------------------------------------

class PipelinedCRC32Checker(LiteXModule):
    """LiteEthMACCRC32Checker (64-bit): same frames (CRC removed), without stalls between them. Errors
    are only given on the last word, for the whole frame, those of its other words included."""
    def __init__(self, sink, source, error):
        ce       = Signal()
        self.crc = crc = PipelinedCRC32()
        self.comb += [
            sink.ready.eq(ce),
            crc.ce.eq(ce),
            crc.valid.eq(sink.valid),
            crc.data.eq(sink.data),
            crc.be.eq(sink.be),
            crc.last.eq(sink.last),
        ]
        self.control = control = _Delay(ce, 5,
            valid = sink.valid,
            last  = sink.valid & sink.last,
            be    = sink.be,
            error = sink.valid & ((sink.error & sink.be) != 0),
        )
        self.data = data = _Delay(ce, 4, data=crc.data1)

        # CRC of a frame with its CRC, for each number of bytes in the last word.
        s4, s5  = control.stages[4], control.stages[5]
        differs = Signal(8)
        bad     = Signal()
        self.sync += If(ce,
            [differs[n - 1].eq(crc.crc != _crc(8*(8 - n), LiteEthMACCRC32.check, 0)) for n in range(1, 9)],
            bad.eq(Cat(*[differs[n - 1] & s4["be"][n - 1] & (~s4["be"][n] if n < 8 else 1) for n in range(1, 9)]) != 0),
        )

        # A word is held until the next one, which tells whether it ends the frame.
        held, final = Signal(), Signal() # final: the last one, output without waiting.
        held_data   = Signal(64)
        held_be     = Signal(8)
        held_error  = Signal()
        frame_error = Signal() # In the previous words.
        out_ready   = Signal()
        word        = Signal() # The word at the end of the pipeline is taken.
        word_error  = Signal()
        only_crc    = Signal() # Last word without data.
        self.comb += [
            out_ready.eq(~source.valid | source.ready),
            word.eq(s5["valid"] & (~held | out_ready)),
            ce.eq(~s5["valid"] | ~held | out_ready),
            word_error.eq(s5["last"] & (bad | s5["error"] | frame_error)),
            only_crc.eq(s5["last"] & ~s5["be"][4]),
        ]
        self.sync += [
            error.eq(word & s5["last"] & bad),
            If(word,
                frame_error.eq(~s5["last"] & (frame_error | s5["error"])),
                held.eq(~only_crc),
                final.eq(s5["last"] & ~only_crc),
                held_data.eq(data.stages[4]["data"]),
                held_be.eq(Mux(s5["last"], s5["be"][4:], 0xff)),
                held_error.eq(word_error),
            ).Elif(final & out_ready,
                held.eq(0),
                final.eq(0),
            ),
            If(out_ready,
                source.valid.eq(held & (final | s5["valid"])),
                source.data.eq(held_data),
                source.be.eq(held_be),
                source.last.eq(final),
                source.error.eq(Replicate(final & held_error, 8)),
                If(~final & only_crc,
                    source.be.eq(Cat(C(0xf, 4), s5["be"][:4])),
                    source.last.eq(1),
                    source.error.eq(Replicate(word_error, 8)),
                )
            )
        ]
