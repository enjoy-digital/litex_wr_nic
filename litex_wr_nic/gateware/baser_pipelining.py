#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Shorter paths for LiteEth's 10GBASE-R PCS and XGMII adapters, for the 161.13 MHz lane clocks on
GW5: the same behavior a few blocks later (the tests compare them), except the XGMII transmitter,
which always starts frames in lane 0 (LiteEth's also uses lane 4, to average the frame gap)."""

from migen import *
from migen.fhdl.structure import _Assign

from litex.gen import *

from liteeth.common import eth_preamble
from liteeth.phy.parallel.xgmii import LiteEthPHYXGMIIRXAligner
from liteeth.phy.serial.baser.pcs.common import *
from liteeth.phy.serial.baser.pcs.rx import (EBLOCK_R_CTRL, EBLOCK_R_DATA, LBLOCK_R_CTRL,
    LBLOCK_R_DATA, RX_E, RX_INIT)

from litex_wr_nic.gateware.mac_pipelining import replace_logic

# PCS Monitors -------------------------------------------------------------------------------------

class PCSWindowTimer(LiteXModule):
    """Pulse done every count + 1 cycles, from a register (no compare on the 15-bit counter)."""
    def __init__(self, count):
        assert count >= 1
        self.reset = Signal()
        self.done  = Signal()

        # # #

        value = Signal(max=count + 1, reset=count)
        self.sync += [
            self.done.eq(value == 1),
            value.eq(value - 1),
            If(self.reset | self.done,
                self.done.eq(0),
                value.eq(count),
            )
        ]

class PCSRXFastWatchdog(LiteXModule):
    """LiteEth's PCSRXWatchdog for 161 MHz on GW5: same behavior, inputs seen one block later."""
    def __init__(self, watchdog, count_125us):
        self.timer = timer = PCSWindowTimer(count_125us)
        ctrl_sh    = Signal()
        bad_block  = Signal()
        bad_link   = Signal(reset=1)
        saw_ctrl   = Signal()
        errors     = Signal(11, reset=1)          # Bad blocks in the window + 1.
        many       = errors[10]                   # 1023 bad blocks: stops counting.
        bad_count  = Signal(4)                    # Consecutive bad windows.
        good_count = Signal(4)                    # Consecutive good windows.
        reset_req  = Signal()
        status     = Signal()
        self.sync += [
            ctrl_sh.eq(watchdog.rx_block_lock & (watchdog.serdes_rx_hdr == SYNC_CTRL)),
            bad_block.eq(watchdog.rx_block_lock & (watchdog.rx_bad_block | watchdog.rx_sequence_error)),
            bad_link.eq(~watchdog.rx_block_lock | watchdog.rx_high_ber),

            reset_req.eq(0),
            If(ctrl_sh, saw_ctrl.eq(1)),
            If(bad_block & ~many, errors.eq(errors + 1)),
            If(timer.done,
                saw_ctrl.eq(0),
                errors.eq(1),
                If(~saw_ctrl | many,
                    bad_count.eq(bad_count + 1),
                    good_count.eq(0),
                ).Else(
                    bad_count.eq(0),
                    If(good_count != 15, good_count.eq(good_count + 1)),
                ),
                If(bad_count == 15,
                    bad_count.eq(0),
                    reset_req.eq(1),
                ),
                If(good_count == 15, status.eq(1)),
            ),
            If(bad_link,
                status.eq(0),
                good_count.eq(0),
            ),
        ]
        self.comb += [
            watchdog.serdes_rx_reset_req.eq(reset_req),
            watchdog.rx_status.eq(status),
        ]

class PCSRXFastBERMonitor(LiteXModule):
    """LiteEth's PCSRXBERMonitor for 161 MHz on GW5: same behavior, inputs seen one block later."""
    def __init__(self, ber_mon):
        self.timer = timer = PCSWindowTimer(ber_mon.count_window)
        init      = Signal(reset=1)
        bad_hdr   = Signal()
        ber_count = Signal(max=max(ber_mon.threshold, 2))
        last      = Signal() # One invalid header below the threshold.
        hi_ber    = Signal()
        self.comb += [
            timer.reset.eq(init),
            last.eq(ber_count == ber_mon.threshold - 1),
        ]
        self.sync += [
            init.eq(ber_mon.test_mode | ~ber_mon.block_lock),
            bad_hdr.eq((ber_mon.serdes_rx_hdr != SYNC_CTRL) & (ber_mon.serdes_rx_hdr != SYNC_DATA)),
            If(bad_hdr & last,
                hi_ber.eq(1),
            ).Elif(timer.done & ~last,
                hi_ber.eq(0),
            ),
            If(bad_hdr & ~last, ber_count.eq(ber_count + 1)),
            If(init | timer.done, ber_count.eq(0)),
            If(init, hi_ber.eq(0)),
        ]
        self.comb += ber_mon.rx_high_ber.eq(hi_ber)

# PCS Encoder --------------------------------------------------------------------------------------

class XGMIIFastBaseREncoder(LiteXModule):
    """LiteEth's XGMIIBaseREncoder for 161 MHz on GW5: the same blocks, one block later.

    The priority chain on the block formats (Figure 49-7) becomes an AND-OR in two registered steps:
    the formats are exclusive once an all-control transfer with a terminate is not a control block.
    """
    def __init__(self, encoder):
        txd, txc = encoder.xgmii_txd, encoder.xgmii_txc

        # Stage 1: control codes of the lanes, format and staged transfer.
        ctrl = Signal(56, reset_less=True)
        err  = Signal(8,  reset_less=True)
        data = Signal(64, reset_less=True)
        for i in range(8):
            cases = {xgmii: [ctrl[7*i:7*(i + 1)].eq(code), err[i].eq(0)] for xgmii, code in CTRL_CODES.items()}
            cases["default"] = [ctrl[7*i:7*(i + 1)].eq(CTRL_ERROR), err[i].eq(1)]
            self.sync += If(txc[i],
                Case(txd[8*i:8*(i + 1)], cases)
            ).Else(
                *cases["default"]
            )
        self.sync += data.eq(txd)

        def lane(n, char):
            return txd[8*n:8*(n + 1)] == char

        SEQ, START, TERM = XGMII_SEQ_OS, XGMII_START, XGMII_TERM
        O  = C(O_SEQ_OS, 4)
        # (transfer, block type, payload, lanes with control codes).
        formats = [
            (txc == 0x00,                                 None,                None, []),
            ((txc == 0x1f) & lane(4, SEQ),                BLOCK_TYPE_OS_4,     [ctrl[:28], O, data[40:]],            range(0, 4)),
            ((txc == 0x1f) & lane(4, START),              BLOCK_TYPE_START_4,  [ctrl[:28], C(0, 4), data[40:]],      range(0, 4)),
            ((txc == 0x11) & lane(0, SEQ) & lane(4, START), BLOCK_TYPE_OS_START, [data[8:32], O, C(0, 4), data[40:]], []),
            ((txc == 0x11) & lane(0, SEQ) & lane(4, SEQ), BLOCK_TYPE_OS_04,    [data[8:32], O, O, data[40:]],        []),
            ((txc == 0x01) & lane(0, START),              BLOCK_TYPE_START_0,  [data[8:]],                           []),
            ((txc == 0xf1) & lane(0, SEQ),                BLOCK_TYPE_OS_0,     [data[8:32], O, ctrl[28:]],           range(4, 8)),
            ((txc == 0xff) & ~lane(0, TERM),              BLOCK_TYPE_CTRL,     [ctrl],                               range(0, 8)),
        ]
        terms = [BLOCK_TYPE_TERM_0, BLOCK_TYPE_TERM_1, BLOCK_TYPE_TERM_2, BLOCK_TYPE_TERM_3,
                 BLOCK_TYPE_TERM_4, BLOCK_TYPE_TERM_5, BLOCK_TYPE_TERM_6, BLOCK_TYPE_TERM_7]
        for n, block_type in enumerate(terms):
            zeros = [C(0, 7 - n)] if n < 7 else []
            formats.append(((txc == ((0xff << n) & 0xff)) & lane(n, TERM), block_type,
                [data[:8*n], *zeros, ctrl[7*(n + 1):]], range(n + 1, 8)))

        # Stage 2: OR of 4 formats, stage 3: OR of the groups.
        blocks = []
        sels   = []
        for transfer, block_type, payload, lanes in formats:
            sel = Signal(reset_less=True)
            self.sync += sel.eq(transfer)
            sels.append(sel)
            block = Signal(64)
            if block_type is None:
                self.comb += block.eq(data)
            else:
                self.comb += block.eq(Cat(C(block_type, 8), *[p for p in payload if len(p)]))
            bad = Signal()
            if len(lanes):
                self.comb += bad.eq(Cat(*[err[l] for l in lanes]) != 0)
            blocks.append(Replicate(sel, 65) & Cat(block, bad))
        groups  = [Signal(65, reset_less=True) for _ in range(4)]
        is_data = Signal(reset_less=True)
        valid   = Signal(4, reset_less=True)
        for n, group in enumerate(groups):
            self.sync += [
                group.eq(Reduce("OR", blocks[4*n:4*(n + 1)])),
                valid[n].eq(Reduce("OR", sels[4*n:4*(n + 1)])),
            ]
        self.sync += is_data.eq(sels[0])
        # No corresponding block format: error block.
        error = Cat(C(BLOCK_TYPE_CTRL, 8), Replicate(C(CTRL_ERROR, 7), 8), C(1, 1))
        self.sync += [
            Cat(encoder.encoded_tx_data, encoder.tx_bad_block).eq(
                Reduce("OR", groups) | (error & Replicate(valid == 0, 65))),
            encoder.encoded_tx_hdr.eq(Mux(is_data, SYNC_DATA, SYNC_CTRL)),
        ]

# XGMII Transmitter --------------------------------------------------------------------------------

class XGMIIAlignedTX(LiteXModule):
    """Frames (with their preamble) to XGMII, always started in lane 0, 12 bytes or more apart.

    The source has to provide whole frames without gaps (MAC packet FIFO).
    """
    def __init__(self, tx, valid):
        sink, pads = tx.sink, tx.pads
        end   = Signal(8)  # Lane after the last byte.
        idles = Signal(2)
        self.fsm = fsm = FSM(reset_state="IDLE")
        self.comb += [
            pads.tx_ctl.eq(0xff),
            pads.tx_data.eq(Replicate(C(XGMII_IDLE, 8), 8)),
            end.eq(Cat(1, sink.be[:7]) & ~sink.be),
        ]
        fsm.act("IDLE",
            sink.ready.eq(1),
            If(valid,
                pads.tx_ctl.eq(0x01),
                pads.tx_data.eq(Cat(C(XGMII_START, 8), sink.data[8:])),
                NextState("DATA"),
            )
        )
        fsm.act("DATA",
            sink.ready.eq(1),
            pads.tx_ctl.eq(~sink.be),
            *[If(sink.be[n],
                pads.tx_data[8*n:8*(n + 1)].eq(sink.data[8*n:8*(n + 1)]),
            ).Elif(end[n],
                pads.tx_data[8*n:8*(n + 1)].eq(XGMII_TERM),
            ) for n in range(8)],
            If(sink.last,
                NextValue(idles, 1),
                NextState("GAP"),
                If(sink.be[7], NextState("END")),
            )
        )
        fsm.act("END",
            pads.tx_data[:8].eq(XGMII_TERM),
            NextValue(idles, 0),
            NextState("GAP")
        )
        fsm.act("GAP",
            NextValue(idles, 0),
            If(idles == 0, NextState("IDLE"))
        )

# XGMII Receiver -----------------------------------------------------------------------------------

class XGMIIFastRX(LiteXModule):
    """LiteEth's LiteEthPHYXGMIIRX with the characters decoded one block ahead.

    Same beats, except for a start and preamble in a frame without its terminate (a frame that is
    already lost): the first byte is then 0x55 instead of the start character.
    """
    def __init__(self, rx, pads):
        source = rx.source
        self.aligner = aligner = LiteEthPHYXGMIIRXAligner(pads.rx_ctl, pads.rx_data)

        def term(ctl, data):
            return Cat(*[ctl[n] & (data[8*n:8*(n + 1)] == XGMII_TERM) for n in range(8)])

        preamble = C(eth_preamble, 64)
        ctl      = Signal(8)
        data     = Signal(64)
        ctl_d    = Signal(8)
        data_d   = Signal(64)
        term_d   = Signal(8)     # Lanes with a terminate.
        ctl_ok   = Signal()
        data_ok  = Signal(7)
        start    = Signal()      # Start and preamble.
        be       = Signal(8)     # Lanes before the terminate.
        partial  = Signal()
        self.sync += [
            ctl.eq(aligner.aligned_ctl),
            data.eq(aligner.aligned_data),

            ctl_d.eq(ctl),
            data_d.eq(data),
            term_d.eq(term(ctl, data)),
            ctl_ok.eq((ctl == 0x01) & (data[:8] == XGMII_START)),
            [data_ok[n - 1].eq(data[8*n:8*(n + 1)] == preamble[8*n:8*(n + 1)]) for n in range(1, 8)],

            source.data.eq(data_d),
            start.eq(ctl_ok & (data_ok == 0x7f)),
            If(ctl_ok & (data_ok == 0x7f), source.data[:8].eq(preamble[:8])),
            partial.eq(term_d != 0),
            [be[n].eq(term_d[:n + 1] == 0) for n in range(8)],
        ]
        # The next block tells whether a whole one is the last.
        self.fsm = fsm = FSM(reset_state="IDLE")
        self.comb += [
            source.be.eq(be),
            source.last.eq(source.valid & (partial | term_d[0])),
        ]
        fsm.act("IDLE",
            source.valid.eq(start),
            source.first.eq(start),
            If(start & ~source.last, NextState("RECEIVE"))
        )
        fsm.act("RECEIVE",
            source.valid.eq(1),
            If(source.last, NextState("IDLE"))
        )

# PRBS31 -------------------------------------------------------------------------------------------

class PRBS31ErrorCount(LiteXModule):
    """Number of errors in the last block (a few blocks later), from an adder tree with registers."""
    def __init__(self, errors, enable, count):
        # 3 flags per 2-bit sum, then pairs of sums.
        flags = Signal(len(errors), reset_less=True)
        self.sync += flags.eq(errors & Replicate(enable, len(errors)))
        sums = [Reduce("ADD", list(flags[n:n + 3])) for n in range(0, len(flags), 3)]
        bits = 2
        while True:
            regs = [Signal(bits, reset_less=True) for _ in sums]
            self.sync += [reg.eq(s) for reg, s in zip(regs, sums)]
            if len(regs) == 1:
                break
            sums  = [Reduce("ADD", regs[n:n + 2]) for n in range(0, len(regs), 2)]
            bits += 1
        self.comb += count.eq(regs[0])

def add_prbs_pipelining(pcs):
    """PRBS31 generator and checker of a LiteEth PCS: no gate on the clock enables of their states, which
    also run when they are not used, and PRBS31ErrorCount."""
    for prbs31 in (pcs.tx.interface.prbs31, pcs.rx.interface.prbs31):
        statements = prbs31._fragment.sync["sys"]
        gated,     = statements
        assert isinstance(gated, If) and gated.cond is prbs31.enable and not gated.f
        statements[:] = gated.t
    interface = pcs.rx.interface
    assign,   = [s for s in interface._fragment.comb if isinstance(s, _Assign) and s.l is interface.rx_error_count]
    interface._fragment.comb.remove(assign)
    interface.submodules += PRBS31ErrorCount(interface.prbs31.data_out, interface.cfg_rx_prbs31_enable,
        interface.rx_error_count)

# Gearboxes ----------------------------------------------------------------------------------------

class FastTXGearbox(LiteXModule):
    """LiteEth's GW5BASERTXGearbox for 161 MHz on GW5: same behavior, but the shift of the window is
    enabled by copies of ce (always equal to offset > 4), instead of a compare on the offset.

    ces: more copies of ce, for the logic before the gearbox.
    output_register: one more register on the output, one cycle later: the register that drives the
    transceiver can then be placed next to it, far from the gearbox."""
    def __init__(self, gearbox, ncopies=1, output_register=False):
        ce      = gearbox.ce
        output  = gearbox.output
        if output_register:
            output = Signal(64)
            output.attr.add(("syn_preserve", 1))
            self.sync += gearbox.output.eq(output)
        self.ces = ces = Signal(ncopies)
        ces.attr.add(("syn_preserve", 1))
        loads   = Signal(4) # Copies of ce.
        loads.attr.add(("syn_preserve", 1))
        window  = Signal(132)
        shifted = Cat(window[66:], *[gearbox.header[1 - n] for n in range(2)],
            *[gearbox.data[63 - n] for n in range(64)])
        offset  = Signal(7)
        ce_next = Signal()
        coarse  = Signal(64 + 7)
        fine    = Signal(3)
        padded  = Cat(window, Constant(0, 4))
        self.comb += ce_next.eq(~ce | (offset > 6))
        self.sync += [
            ce.eq(ce_next),
            loads.eq(Replicate(ce_next, len(loads))),
            ces.eq(Replicate(ce_next, len(ces))),
            If(ce, offset.eq(offset - 2)).Else(offset[6].eq(1)), # + 64.
            [If(loads[n], window[33*n:33*(n + 1)].eq(shifted[33*n:33*(n + 1)])) for n in range(4)],
            Case(offset[3:], {n: coarse.eq(padded[8*n:8*n + 71]) for n in range(9)}),
            fine.eq(offset[:3]),
            Case(fine, {n: output.eq(coarse[n:n + 64]) for n in range(8)}),
        ]

class FastRXGearbox(LiteXModule):
    """LiteEth's GW5BASERRXGearbox for 161 MHz on GW5: same behavior, with one small adder on the
    offset instead of two and a multiplexer.

    ces: more copies of ce, for the logic after the gearbox.
    input_register: one more register on the input, one cycle later: the register that samples the
    transceiver can then be placed next to it, far from the gearbox."""
    def __init__(self, gearbox, ncopies=1, input_register=False):
        self.ces = ces = Signal(ncopies)
        ces.attr.add(("syn_preserve", 1))
        data    = gearbox.input
        valid   = gearbox.input_valid
        if input_register:
            data, valid = Signal(64), Signal(reset=1) # As input_valid.
            for signal in [data, valid]:
                signal.attr.add(("syn_preserve", 1))
            self.sync += [data.eq(gearbox.input), valid.eq(gearbox.input_valid)]
        window  = Signal(192)
        offset  = Signal(7)
        output  = Signal()
        slip    = Signal()
        coarse  = Signal(66 + 7)
        fine    = Signal(3)
        valid_d = Signal()
        block   = Signal(66)
        self.comb += [
            output.eq(~offset[6]), # offset < 64.
            Cat(*[gearbox.header[1 - n] for n in range(2)]).eq(block[:2]),
            Cat(*[gearbox.data[63 - n]  for n in range(64)]).eq(block[2:]),
        ]
        self.sync += [
            slip.eq((slip | gearbox.slip) & ~valid),
            If(valid,
                window.eq(Cat(window[64:], data)),
                # + 2 with a block, - 64 without.
                offset.eq(offset[:6] + Cat(slip | gearbox.slip, output)),
                Case(offset[3:6], {n: coarse.eq(window[8*n:8*n + 73]) for n in range(8)}),
            ),
            fine.eq(offset[:3]),
            valid_d.eq(valid & output),
            Case(fine, {n: block.eq(coarse[n:n + 66]) for n in range(8)}),
            gearbox.ce.eq(valid_d),
            ces.eq(Replicate(valid_d, len(ces))),
        ]

# BASE-R Pipelining --------------------------------------------------------------------------------

def add_baser_pipelining(phy):
    """Shorten the paths of a LiteEth 10GBASE-R PHY with soft gearboxes (before finalize)."""
    pcs, pma = phy.pcs, phy.pma
    # LiteEth's monitors compare their 125 us timers in line with their counters.
    interface = pcs.rx.interface
    replace_logic(interface.ber_mon,  PCSRXFastBERMonitor(interface.ber_mon))
    replace_logic(interface.watchdog, PCSRXFastWatchdog(interface.watchdog,
        count_125us=int(125e-6*phy.linerate/66)))
    # 16-way priority chain on the block formats.
    replace_logic(pcs.tx.encoder, XGMIIFastBaseREncoder(pcs.tx.encoder))
    # XGMII adapters. The enable of the transmitter already gates its valid.
    phy.xgmii_tx.pads = phy.xgmii_pads
    replace_logic(phy.xgmii_tx, XGMIIAlignedTX(phy.xgmii_tx, valid=phy.tx_pipe.source.valid))
    replace_logic(phy.xgmii_rx, XGMIIFastRX(phy.xgmii_rx, phy.xgmii_pads))

    # Receive state machine: apply its next state (substituted blocks) one block later, from a
    # register.
    rx        = pcs.rx
    actions   = rx._fragment.comb.pop()
    assert isinstance(actions, If) and actions.cond.op == "=="
    state     = actions.cond.operands[0]
    state_r   = Signal.like(state)
    rxd, rxc  = Signal(64), Signal(8)
    rx.sync += [
        state_r.eq(state),
        rxd.eq(rx.decoder.xgmii_rxd),
        rxc.eq(rx.decoder.xgmii_rxc),
    ]
    rx.comb += If(state_r == RX_INIT,
        rx.xgmii_rxd.eq(LBLOCK_R_DATA),
        rx.xgmii_rxc.eq(LBLOCK_R_CTRL),
    ).Elif(state_r == RX_E,
        rx.xgmii_rxd.eq(EBLOCK_R_DATA),
        rx.xgmii_rxc.eq(EBLOCK_R_CTRL),
    ).Else(
        rx.xgmii_rxd.eq(rxd),
        rx.xgmii_rxc.eq(rxc),
    )

    # Gearboxes.
    tx_gearbox = FastTXGearbox(pma.tx_gearbox, ncopies=2, output_register=True)
    rx_gearbox = FastRXGearbox(pma.rx_gearbox, ncopies=2, input_register=True)
    replace_logic(pma.tx_gearbox, tx_gearbox)
    replace_logic(pma.rx_gearbox, rx_gearbox)
    # A copy of the block enables for each large user.
    for ce, copy in [(pcs.ce_eth_tx, tx_gearbox.ces[0]), (phy.xgmii_tx.ce, tx_gearbox.ces[1]),
                     (pcs.ce_eth_rx, rx_gearbox.ces[0]), (phy.xgmii_rx.ce, rx_gearbox.ces[1])]:
        assign, = [s for s in phy._fragment.comb if isinstance(s, _Assign) and s.l is ce]
        phy._fragment.comb.remove(assign)
        phy.comb += ce.eq(copy)

    if phy.with_prbs:
        add_prbs_pipelining(pcs)

    # Register the slip requests to the receive gearbox (the block sync waits after them).
    slip = pma.rx_gearbox.slip
    slip_assign, = [s for s in pma._fragment.comb if isinstance(s, _Assign) and s.l is slip]
    pma._fragment.comb.remove(slip_assign)
    pma.sync.eth_rx += slip_assign
