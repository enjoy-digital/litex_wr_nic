#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2015-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# Copyright (c) 2022 Tongchen126 <https://github.com/tongchen126>
# Copyright (c) 2015-2018 Sebastien Bourdeauducq <sb@m-labs.hk>
# Copyright (c) 2021 Leon Schuermann <leon@is.currently.online>
# Copyright (c) 2017 whitequark <whitequark@whitequark.org>
# SPDX-License-Identifier: BSD-2-Clause

"""Packet SRAMs between the Ethernet MAC and the LitePCIe DMAs.

Each direction has one Block RAM divided in slots of 2**n 64-bit words, with a write port and a read
port. The PCIe side is a descriptor stream and a data stream (LitePCIeDMAWriter/Reader without table):

- Writer (RX): MAC -> SRAM slot -> host slot. The descriptors are queued: a frame is read from the
  SRAM while the previous one is still being written to the host.
- Reader (TX): host slot -> SRAM slot -> MAC. The descriptors are queued and the frames are fetched
  ahead: the next slots are filled while the current one is sent.

With LiteEthMACEvents, the driver has no register to read: the number of frames sent is written to the
host memory, and it asks for its next interrupt instead of getting one for each frame.

Words are in host order: the first byte of a frame is in bits 7:0, also at the lowest host address.
"""

from litex.gen import *
from litex.gen.genlib.misc import WaitTimer

from liteeth.common import *

from litex.soc.interconnect.csr import *
from litex.soc.interconnect.csr_eventmanager import *

from litepcie.common       import dma_layout
from litepcie.frontend.dma import descriptor_layout

# Constants ----------------------------------------------------------------------------------------

rx_header_length = 16     # Bytes, before the frame in the host buffer.
rx_header_valid  = 1 << 0 # Flags.

# Helpers ------------------------------------------------------------------------------------------

def get_slot_bits(nslots):
    return max(log2_int(nslots, need_pow2=False), 1)

def words_to_bytes(words):
    return Cat(Constant(0, 3), words)

# SRAM Read Pipe -----------------------------------------------------------------------------------

class LiteEthMACSRAMReadPipe(LiteXModule):
    """Read a SRAM as a stream: 1 word per cycle, 2 cycles of latency, Block RAM output registered.

    With ``sink.bypass``, ``sink.data`` is output in place of a SRAM word."""
    def __init__(self, mem):
        self.sink   = sink   = stream.Endpoint([("adr", bits_for(mem.depth - 1)), ("be", 8), ("bypass", 1), ("data", 64)])
        self.source = source = stream.Endpoint([("data", 64), ("be", 8)])

        # # #

        # READ_FIRST: the data read is kept while stalled, also if its slot is written again (as the
        # generated Verilog; Migen simulates a WRITE_FIRST port with an address register).
        port = mem.get_port(has_re=True, mode=READ_FIRST)
        self.specials += port

        ce     = Signal()
        valid  = Signal()
        last   = Signal()
        be     = Signal(8)
        bypass = Signal()
        data   = Signal(64)
        self.comb += [
            ce.eq(~source.valid | source.ready),
            sink.ready.eq(ce),
            port.adr.eq(sink.adr),
            port.re.eq(ce),
        ]
        self.sync += If(ce,
            # Block RAM.
            valid.eq(sink.valid),
            last.eq(sink.last),
            be.eq(sink.be),
            bypass.eq(sink.bypass),
            data.eq(sink.data),
            # Output register.
            source.valid.eq(valid),
            source.last.eq(last),
            source.be.eq(be),
            If(bypass,
                source.data.eq(data)
            ).Else(
                source.data.eq(port.dat_r)
            )
        )

# MAC SRAM Writer ----------------------------------------------------------------------------------

class LiteEthMACSRAMWriter(LiteXModule):
    """RX: Ethernet MAC -> SRAM -> PCIe DMA.

    The host slots are used in ring order from slot 0 (after ``enable`` is set): a frame waits in the
    SRAM until the software has cleared the next slot. A slot is only reported pending (and its IRQ
    sent) once the last write request of the frame has been emitted (``done``).

    With ``with_header``, the frame is written at offset 16 of the host buffer and, once it is written,
    a 16-byte header at offset 0 (little-endian fields)::

        0: length   (16-bit): bytes of the frame, without header and FCS.
        2: flags    (16-bit): 0x0001 (valid).
        4: seq      (32-bit): frame number since enable was set, from 0.
        8: reserved (64-bit): 0.

    The lengths written are rounded up to 16 bytes: LitePCIe registers a word of the write requests
    before arbitrating them with the Completions. The read of ``pending_slots`` could then complete
    before a last write request of only one word, not with two words or more (64-bit PHY).

    When ``enable`` is cleared, the frames not yet given to the DMA are dropped. ``pending_slots``
    then reads 0 once the last write request has been emitted: the slots are free and the ring
    restarts from slot 0.

    ``status`` (only used with the header) writes ``count`` (32-bit, 0 up to 16 bytes) at ``address``
    in the host memory, between two frames. ``status_done`` pulses once its write request is emitted.
    """
    autocsr_exclude = {"mem"} # Not on the CSR bus.

    def __init__(self, depth, nslots=2, with_header=False):
        self.sink   = sink   = stream.Endpoint(eth_phy_description(64)) # From MAC.
        self.desc   = desc   = stream.Endpoint(descriptor_layout())     # To PCIe DMA.
        self.source = source = stream.Endpoint(dma_layout(64))          # To PCIe DMA.
        self.done   = Signal()                                          # From PCIe DMA: IRQ.
        self.irq    = Signal()                                          # To MSI.

        self.status      = status = stream.Endpoint([("address", 32), ("count", 32)]) # From Events.
        self.status_done = Signal()   # To Events.
        self.run         = Signal()   # To Events: enabled.
        self.count       = Signal(32) # To Events: frames written since enable was set.
        self.waiting     = Signal()   # To Events: frame waiting in the SRAM.

        # Parameters.
        slotbits    = get_slot_bits(nslots)
        wordbits    = bits_for(depth - 1)
        lengthbits  = bits_for(8*depth)
        header_size = rx_header_length if with_header else 0

        # CSRs.
        self._slot            = CSRStatus(slotbits)
        self._length          = CSRStatus(lengthbits)
        self._errors          = CSRStatus(32)
        self._enable          = CSRStorage()
        self._pending_slots   = CSRStatus(nslots)
        self._pending_clear   = CSRStorage(nslots)
        self._pending_length  = CSRStatus(32*nslots)
        self._pcie_host_addrs = CSRStorage(32*nslots)

        # Event Manager.
        self.ev           = EventManager()
        self.ev.available = EventSourceLevel()
        self.ev.finalize()

        # # #

        # SRAM.
        self.mem = mem = Memory(64, nslots*2**wordbits)
        self.specials += mem

        # Run --------------------------------------------------------------------------------------
        # Cleared with enable, set again once the frames in flight are finished.
        run     = self.run
        drained = Signal()
        self.sync += If(~self._enable.storage,
            run.eq(0)
        ).Elif(drained,
            run.eq(1)
        )

        # MAC -> SRAM ------------------------------------------------------------------------------
        # The MAC can't be stalled: frames are dropped (and counted) when no slot is available or
        # when they do not fit in a slot.
        self.buffer = buffer = stream.Buffer(eth_phy_description(64))
        self.comb += [
            sink.connect(buffer.sink, omit={"ready"}),
            sink.ready.eq(1),
            buffer.source.ready.eq(1),
        ]
        sink = buffer.source

        slot   = Signal(slotbits)
        words  = Signal(wordbits + 1)
        used   = Signal(max=nslots + 1) # SRAM slots used.
        accept = Signal()
        write  = Signal()
        errors = self._errors.status
        error  = Signal() # Of the current frame.
        beat_error = Signal()
        self.comb += beat_error.eq((sink.error & sink.be) != 0)

        self.stat_fifo = stat_fifo = stream.SyncFIFO([("slot", slotbits), ("length", lengthbits)], nslots)
        self.sync += stat_fifo.sink.valid.eq(0)

        drop = Signal()
        self.fsm = fsm = FSM(reset_state="WRITE")
        fsm.act("WRITE",
            If(sink.valid,
                # Start of frame: check that it is not empty and can be stored.
                If(words == 0,
                    accept.eq(run & sink.be[0] & (used != nslots)),
                    drop.eq(  run & sink.be[0] & (used == nslots)),
                # Then check that it fits.
                ).Else(
                    accept.eq(words != depth),
                    drop.eq(  words == depth),
                ),
                write.eq(accept),
                NextValue(words, words + 1),
                NextValue(error, error | beat_error),
                If(~accept & ~sink.last,
                    NextState("DISCARD")
                ),
                If(~accept | sink.last,
                    NextValue(words, 0),
                    NextValue(error, 0),
                )
            )
        )
        fsm.act("DISCARD",
            If(sink.valid & sink.last,
                NextState("WRITE")
            )
        )
        frame_push = Signal()
        frame_pop  = Signal()
        self.comb += frame_push.eq(write & sink.last & ~error & ~beat_error)
        self.sync += [
            If(drop, errors.eq(errors + 1)),
            stat_fifo.sink.slot.eq(slot),
            stat_fifo.sink.length.eq(words_to_bytes(words[:wordbits]) + stream.byte_count(sink.be)),
            If(frame_push,
                stat_fifo.sink.valid.eq(1),
                slot.eq(slot + 1),
                If(slot == (nslots - 1),
                    slot.eq(0)
                )
            ),
            used.eq(used + frame_push - frame_pop),
        ]

        wrport = mem.get_port(write_capable=True, mode=READ_FIRST)
        self.specials += wrport
        self.comb += [
            wrport.adr.eq(Cat(words[:wordbits], slot)),
            wrport.dat_w.eq(sink.data),
            wrport.we.eq(write),
        ]

        # Status.
        self.comb += [
            self._slot.status.eq(stat_fifo.source.slot),
            self._length.status.eq(stat_fifo.source.length),
            self.ev.available.trigger.eq(stat_fifo.source.valid),
            self.waiting.eq(stat_fifo.source.valid),
        ]

        # Host Slots -------------------------------------------------------------------------------
        host_slot       = Signal(slotbits) # Next slot of the ring.
        host_addrs      = Array(self._pcie_host_addrs.storage[32*i:32*(i + 1)] for i in reversed(range(nslots)))
        pending         = Signal(nslots)   # Written, not cleared yet by the software.
        busy            = Signal(nslots)   # Pending or being written.
        busy_set        = Signal(nslots)
        pending_set     = Signal(nslots)
        pending_clear   = Signal(nslots)
        pending_lengths = Array(Signal(lengthbits) for i in range(nslots))
        self.comb += [
            If(self._pending_clear.re, pending_clear.eq(self._pending_clear.storage & pending)),
            # When disabled, slots being written are also reported (slot 0 for the other writes).
            self._pending_slots.status.eq(Mux(run, pending, busy | Mux(drained, 0, 1))),
        ]
        self.comb += [self._pending_length.status[32*i:32*(i + 1)].eq(pending_lengths[nslots - 1 - i]) for i in range(nslots)]
        self.sync += [
            pending.eq((pending & ~pending_clear) | pending_set),
            busy.eq(   (busy    & ~pending_clear) | busy_set),
            If(~run & drained,
                pending.eq(0),
                busy.eq(0),
            )
        ]

        # SRAM -> PCIe DMA -------------------------------------------------------------------------
        # A frame (or a status) is done with its last descriptor, the only one with an IRQ.
        self.desc_fifo = desc_fifo = stream.SyncFIFO(descriptor_layout(), 8, buffered=True)
        self.comb += desc_fifo.source.connect(desc)

        # One entry more than the slots: a status can be in flight with a frame in each slot.
        self.busy_fifo = busy_fifo = stream.SyncFIFO(
            [("slot", slotbits), ("length", lengthbits), ("status", 1)], nslots + 1)

        self.read_pipe  = read_pipe  = LiteEthMACSRAMReadPipe(mem)
        # Timings: the DMA's ready would go through the read pipe to the end of frame logic.
        self.pipe_ready = pipe_ready = stream.PipeReady([("data", 64)])
        self.comb += [
            read_pipe.source.connect(pipe_ready.sink, keep={"valid", "ready", "data"}),
            pipe_ready.source.connect(source, keep={"valid", "ready", "data"}),
        ]

        host_addr = Signal(32)
        seq       = Signal(32)
        count     = Signal(wordbits)
        count_max = Signal(wordbits)
        dma_words = Signal(wordbits + 1)
        length    = stat_fifo.source.length
        header    = Cat(length, Constant(0, 16 - lengthbits), Constant(rx_header_valid, 16), seq)
        status_we    = Signal() # Writing a status, not a frame.
        status_count = Signal(32)

        frame_end = [
            frame_pop.eq(~status_we),
            busy_fifo.sink.valid.eq(1),
            NextState("IDLE"),
        ]
        self.comb += [
            dma_words.eq(count_max + 1),
            stat_fifo.source.ready.eq(frame_pop),
            busy_fifo.sink.slot.eq(host_slot),
            busy_fifo.sink.length.eq(length),
            busy_fifo.sink.status.eq(status_we),
            read_pipe.sink.adr.eq(Cat(count, stat_fifo.source.slot)),
        ]
        self.dma_fsm = dma_fsm = FSM(reset_state="IDLE")
        dma_fsm.act("IDLE",
            NextValue(count, 0),
            NextValue(count_max, Cat(1, (length - 1)[4:])), # Even number of words.
            NextValue(host_addr, host_addrs[host_slot]),
            NextValue(status_we, 0),
            If(stat_fifo.source.valid,
                # Disabled: drop.
                If(~run,
                    frame_pop.eq(1)
                ).Elif(~Array(busy)[host_slot],
                    NextState("DESC")
                )
            ),
            # A status is a header alone.
            *([If(status.valid & run,
                status.ready.eq(1),
                NextValue(host_addr, status.address),
                NextValue(status_we, 1),
                NextValue(status_count, status.count),
                NextState("HEADER")
            )] if with_header else [])
        )
        dma_fsm.act("DESC",
            desc_fifo.sink.valid.eq(1),
            desc_fifo.sink.address.eq(host_addr + header_size),
            desc_fifo.sink.length.eq(words_to_bytes(dma_words)),
            desc_fifo.sink.irq_disable.eq(int(with_header)),
            If(desc_fifo.sink.ready,
                busy_set.eq(1 << host_slot),
                NextState("DATA")
            )
        )
        dma_fsm.act("DATA",
            read_pipe.sink.valid.eq(1),
            If(read_pipe.sink.ready,
                NextValue(count, count + 1),
                If(count == count_max,
                    *([NextState("HEADER")] if with_header else frame_end)
                )
            )
        )
        if with_header:
            dma_fsm.act("HEADER",
                desc_fifo.sink.address.eq(host_addr),
                desc_fifo.sink.length.eq(header_size),
                desc_fifo.sink.valid.eq(read_pipe.sink.ready),
                read_pipe.sink.valid.eq(desc_fifo.sink.ready),
                read_pipe.sink.bypass.eq(1),
                read_pipe.sink.data.eq(Mux(status_we, status_count, header)),
                If(desc_fifo.sink.ready & read_pipe.sink.ready,
                    NextState("HEADER-RESERVED")
                )
            )
            dma_fsm.act("HEADER-RESERVED",
                read_pipe.sink.valid.eq(1),
                read_pipe.sink.bypass.eq(1),
                If(read_pipe.sink.ready, *frame_end)
            )
        self.sync += [
            If(busy_fifo.sink.valid & ~status_we,
                seq.eq(seq + 1),
                host_slot.eq(host_slot + 1),
                If(host_slot == (nslots - 1),
                    host_slot.eq(0)
                )
            ),
            If(~run & drained,
                seq.eq(0),
                host_slot.eq(0),
            )
        ]

        # PCIe DMA Done ----------------------------------------------------------------------------
        done       = Signal()
        frame_done = Signal()
        self.sync += [
            done.eq(self.done), # Timings.
            self.irq.eq(frame_done),
            If(frame_done,
                self.count.eq(self.count + 1),
                pending_lengths[busy_fifo.source.slot].eq(busy_fifo.source.length),
            ),
            If(~run & drained, self.count.eq(0)),
        ]
        self.comb += [
            busy_fifo.source.ready.eq(done),
            frame_done.eq(      done & ~busy_fifo.source.status),
            self.status_done.eq(done &  busy_fifo.source.status),
            If(frame_done, pending_set.eq(1 << busy_fifo.source.slot)),
            # The frames in flight are done, none is waiting.
            drained.eq((used == 0) & dma_fsm.ongoing("IDLE") & ~busy_fifo.source.valid),
        ]

# MAC SRAM Reader ----------------------------------------------------------------------------------

class LiteEthMACSRAMReader(LiteXModule):
    """TX: PCIe DMA -> SRAM -> Ethernet MAC.

    The software writes slot, length and the slot's host address, then start (when ``ready``). Frames
    are fetched and sent in this order. A frame is only sent once it is completely in the SRAM: the
    MAC gets it without gaps. ``level`` counts the frames started and not done, a frame is done (IRQ,
    ``pending_slots``, ``count``) once it has been read from the SRAM: its slot can be started again.

    ``command`` does the same as slot, length and start with only one write."""
    autocsr_exclude = {"mem"} # Not on the CSR bus.

    def __init__(self, depth, nslots=2, with_command=False):
        self.desc   = desc   = stream.Endpoint(descriptor_layout())     # To PCIe DMA.
        self.sink   = sink   = stream.Endpoint(dma_layout(64))          # From PCIe DMA.
        self.source = source = stream.Endpoint(eth_phy_description(64)) # To MAC.
        self.irq    = Signal()                                          # To MSI.
        self.count  = Signal(32)                                        # To Events: frames done.

        # Parameters.
        slotbits   = get_slot_bits(nslots)
        wordbits   = bits_for(depth - 1)
        lengthbits = bits_for(8*depth)

        # CSRs.
        self._start           = CSR()
        self._ready           = CSRStatus()
        self._level           = CSRStatus(bits_for(nslots))
        self._slot            = CSRStorage(slotbits,   reset_less=True)
        self._length          = CSRStorage(lengthbits, reset_less=True)
        self._pcie_host_addrs = CSRStorage(32*nslots)
        self._pending_slots   = CSRStatus(nslots)
        self._pending_clear   = CSRStorage(nslots)
        if with_command:
            self._command = CSRStorage(fields=[
                CSRField("length", size=16, description="Length of the frame."),
                CSRField("slot",   size=8,  description="Slot."),
            ], description="Start a frame.")

        # Event Manager.
        self.ev      = EventManager()
        self.ev.done = EventSourcePulse()
        self.ev.finalize()

        # # #

        # SRAM.
        self.mem = mem = Memory(64, nslots*2**wordbits)
        self.specials += mem

        # Commands ---------------------------------------------------------------------------------
        slot_layout = [("slot", slotbits), ("length", lengthbits)]
        level       = Signal(max=nslots + 1)
        ready       = Signal()
        start       = Signal()
        done        = Signal()
        self.cmd_fifo = cmd_fifo = stream.SyncFIFO(slot_layout, nslots)
        self.comb += [
            ready.eq(level != nslots),
            start.eq(self._start.re & ready),
            cmd_fifo.sink.valid.eq(start),
            cmd_fifo.sink.slot.eq(self._slot.storage),
            cmd_fifo.sink.length.eq(self._length.storage),
            self._ready.status.eq(ready),
            self._level.status.eq(level),
        ]
        if with_command:
            self.comb += If(self._command.re,
                start.eq(ready),
                cmd_fifo.sink.slot.eq(self._command.storage[16:24]),
                cmd_fifo.sink.length.eq(self._command.storage[0:16]),
            )
        self.sync += level.eq(level + start - done)

        # Fetch: Descriptors -> PCIe DMA -----------------------------------------------------------
        self.desc_fifo  = desc_fifo  = stream.SyncFIFO(descriptor_layout(), 4, buffered=True)
        self.fetch_fifo = fetch_fifo = stream.SyncFIFO(slot_layout, nslots) # Being fetched.
        self.comb += desc_fifo.source.connect(desc)

        host_addrs = Array(self._pcie_host_addrs.storage[32*i:32*(i + 1)] for i in reversed(range(nslots)))
        host_addr  = Signal(32)
        words      = Signal(wordbits + 1)
        self.fetch_fsm = fetch_fsm = FSM(reset_state="IDLE")
        fetch_fsm.act("IDLE",
            NextValue(host_addr, host_addrs[cmd_fifo.source.slot]),
            NextValue(words, (cmd_fifo.source.length + 7)[3:]),
            If(cmd_fifo.source.length == 0, # Not a frame, but a DMA length of 0 would be 4KB.
                NextValue(words, 1)
            ),
            If(cmd_fifo.source.valid,
                NextState("DESC")
            )
        )
        fetch_fsm.act("DESC",
            desc_fifo.sink.valid.eq(1),
            If(desc_fifo.sink.ready,
                fetch_fifo.sink.valid.eq(1),
                cmd_fifo.source.ready.eq(1),
                NextState("IDLE")
            )
        )
        self.comb += [
            desc_fifo.sink.address.eq(host_addr),
            desc_fifo.sink.length.eq(words_to_bytes(words)),
            desc_fifo.sink.irq_disable.eq(1),
            cmd_fifo.source.connect(fetch_fifo.sink, keep={"slot", "length"}),
        ]

        # Fetch: PCIe DMA -> SRAM ------------------------------------------------------------------
        # The frames are delimited by last: a failed read request does not shift the next frames.
        self.play_fifo = play_fifo = stream.SyncFIFO(slot_layout, nslots) # In the SRAM.
        count  = Signal(wordbits)
        wrport = mem.get_port(write_capable=True, mode=READ_FIRST)
        self.specials += wrport
        self.comb += [
            sink.ready.eq(1),
            wrport.adr.eq(Cat(count, fetch_fifo.source.slot)),
            wrport.dat_w.eq(sink.data),
            wrport.we.eq(sink.valid),
            fetch_fifo.source.ready.eq(sink.valid & sink.last),
            fetch_fifo.source.connect(play_fifo.sink, keep={"slot", "length"}),
            play_fifo.sink.valid.eq(sink.valid & sink.last),
        ]
        self.sync += If(sink.valid,
            count.eq(count + 1),
            If(sink.last, count.eq(0))
        )

        # Play: SRAM -> MAC ------------------------------------------------------------------------
        self.read_pipe = read_pipe = LiteEthMACSRAMReadPipe(mem)
        # Timings: the MAC's ready is long and its padding/CRC start from source.
        self.pipe_ready = pipe_ready = stream.PipeReady(read_pipe.source.description)
        self.pipe_valid = pipe_valid = stream.PipeValid(read_pipe.source.description)
        self.comb += [
            read_pipe.source.connect(pipe_ready.sink),
            pipe_ready.source.connect(pipe_valid.sink),
            pipe_valid.source.connect(source),
        ]

        play_count     = Signal(wordbits)
        play_count_max = Signal(wordbits)
        play_last      = Signal()
        self.play_fsm = play_fsm = FSM(reset_state="IDLE")
        play_fsm.act("IDLE",
            NextValue(play_count, 0),
            NextValue(play_count_max, (play_fifo.source.length - 1)[3:]),
            If(play_fifo.source.length == 0,
                NextValue(play_count_max, 0)
            ),
            If(play_fifo.source.valid,
                NextState("READ")
            )
        )
        play_fsm.act("READ",
            read_pipe.sink.valid.eq(1),
            If(read_pipe.sink.ready,
                NextValue(play_count, play_count + 1),
                If(play_last,
                    done.eq(1),
                    play_fifo.source.ready.eq(1),
                    NextState("IDLE")
                )
            )
        )
        self.comb += [
            play_last.eq(play_count == play_count_max),
            read_pipe.sink.adr.eq(Cat(play_count, play_fifo.source.slot)),
            read_pipe.sink.last.eq(play_last),
            read_pipe.sink.be.eq(Mux(play_last, eth_packet_last_mask(64, play_fifo.source.length), 0xff)),
        ]

        # Done -------------------------------------------------------------------------------------
        pending       = self._pending_slots.status
        pending_set   = Signal(nslots)
        pending_clear = Signal(nslots)
        self.comb += [
            If(done, pending_set.eq(1 << play_fifo.source.slot)),
            If(self._pending_clear.re, pending_clear.eq(self._pending_clear.storage)),
            self.ev.done.trigger.eq(self.irq),
        ]
        self.sync += [
            pending.eq((pending & ~pending_clear) | pending_set),
            self.irq.eq(done),
            self.count.eq(self.count + done),
        ]

# MAC Events ---------------------------------------------------------------------------------------

class LiteEthMACEvents(LiteXModule):
    """Interrupts on request and TX status in the host memory.

    The MSI is not ordered with the writes to the host memory: it can be there before the frame it
    signals, and a driver that sees nothing after a MSI has to read a register, or it could miss this
    frame. Here the driver asks for each interrupt, with what it has already seen:

    - ``rx_arm``: write the ``seq`` of the next frame to receive. One interrupt is sent once this
      frame is written to the host, at once if it already is.
    - ``tx_arm``: write a number of frames sent. One interrupt is sent once the status in the host
      memory has reached it, at once if it already has.

    A driver that does not see yet the frame of an interrupt only has to ask again: nothing is lost,
    nothing is read. There is no interrupt between the interrupt and the next request (polling).

    The RX interrupt can be delayed (moderation): ``rx_usecs`` after the frame, or when ``rx_frames``
    frames are waiting.

    The TX status (number of frames done since reset, 32-bit, in 16 bytes) is written to
    ``status_addr`` when no RX frame is waiting, or when a quarter of the slots is done, or when an
    interrupt is requested.

    While ``enable`` is 0: no status and one interrupt per frame (drivers without support for this)."""
    def __init__(self, writer, reader, ntxslots, sys_clk_freq):
        self.rx_irq = Signal()
        self.tx_irq = Signal()

        # CSRs.
        self._enable      = CSRStorage(description="Interrupts on request and TX status.")
        self._status_addr = CSRStorage(32, description="Host address of the TX status (16 bytes, aligned).")
        self._rx_arm      = CSRStorage(32, description="Request an interrupt once this RX frame (seq) is written.")
        self._tx_arm      = CSRStorage(32, description="Request an interrupt once this number of TX frames is done.")
        self._rx_usecs    = CSRStorage(10, description="Max delay of the RX interrupt (us).")
        self._rx_frames   = CSRStorage(6,  description="RX frames waiting that end this delay.")
        self._tx_count    = CSRStatus(32,  description="TX frames done.")

        # # #

        self.comb += self._tx_count.status.eq(reader.count)

        # The counts are only valid while the RX is enabled, and one cycle later when compared.
        valid   = Signal()
        valid_r = Signal()
        self.sync += [
            valid.eq(writer.run & self._enable.storage),
            valid_r.eq(valid),
        ]

        # RX ---------------------------------------------------------------------------------------
        rx_armed   = Signal()
        rx_waiting = Signal(32) # Frames written, not seen by the driver (signed).
        rx_ready   = Signal()
        rx_fire    = Signal()
        rx_timer   = Signal(10)
        self.tick  = tick = WaitTimer(sys_clk_freq/1e6 - 1)
        self.comb += [
            tick.wait.eq(~tick.done),
            rx_ready.eq(rx_armed & valid & valid_r & ~rx_waiting[31] & (rx_waiting != 0)),
            rx_fire.eq(rx_ready & (
                (rx_timer        >= self._rx_usecs.storage) |
                (rx_waiting[:31] >= self._rx_frames.storage))),
        ]
        self.sync += [
            rx_waiting.eq(writer.count - self._rx_arm.storage),
            If(~rx_ready | self._rx_arm.re,
                rx_timer.eq(0)
            ).Elif(tick.done,
                rx_timer.eq(rx_timer + 1)
            ),
            If(rx_fire,         rx_armed.eq(0)),
            If(self._rx_arm.re, rx_armed.eq(1)),
        ]

        # TX Status --------------------------------------------------------------------------------
        status       = writer.status
        written      = Signal(32) # Last count given to the writer.
        reported     = Signal(32) # Last count written to the host.
        written_ok   = Signal()   # Valid since enable.
        reported_ok  = Signal()
        status_busy  = Signal()
        tx_new       = Signal(max=2*ntxslots + 2)
        tx_armed     = Signal()
        self.comb += status.address.eq(self._status_addr.storage)
        self.sync += [
            tx_new.eq(reader.count - written),
            # One status at a time, with a count that can't change while it waits.
            If(~status_busy & valid & valid_r,
                If(~written_ok | ((tx_new != 0) & (~writer.waiting | tx_armed | (tx_new >= max(ntxslots//4, 1)))),
                    status_busy.eq(1),
                    status.valid.eq(1),
                    status.count.eq(reader.count),
                    written.eq(reader.count),
                    written_ok.eq(1),
                    tx_new.eq(0),
                )
            ),
            If(status.ready, status.valid.eq(0)),
            If(writer.status_done,
                reported.eq(written),
                reported_ok.eq(1),
                status_busy.eq(0),
            ),
            If(~valid,
                status_busy.eq(0),
                status.valid.eq(0),
                written_ok.eq(0),
                reported_ok.eq(0),
            )
        ]

        # TX ---------------------------------------------------------------------------------------
        tx_missing = Signal(32) # Signed.
        tx_ok      = Signal()
        tx_fire    = Signal()
        self.comb += tx_fire.eq(tx_armed & tx_ok & reported_ok & ~tx_missing[31])
        self.sync += [
            tx_missing.eq(reported - self._tx_arm.storage),
            tx_ok.eq(reported_ok),
            If(tx_fire,         tx_armed.eq(0)),
            If(self._tx_arm.re, tx_armed.eq(1)),
        ]

        # IRQs -------------------------------------------------------------------------------------
        self.sync += [
            self.rx_irq.eq(Mux(self._enable.storage, rx_fire, writer.irq)),
            self.tx_irq.eq(Mux(self._enable.storage, tx_fire, reader.irq)),
        ]

# MAC SRAM -----------------------------------------------------------------------------------------

class LiteEthMACSRAM(LiteXModule):
    def __init__(self, depth, nrxslots, ntxslots, with_rx_header=False, with_events=False, sys_clk_freq=125e6):
        # The driver finds the frames with the header: it has no register to read.
        if with_events and not with_rx_header:
            raise ValueError("The events need the RX header.")
        self.writer = writer = LiteEthMACSRAMWriter(depth, nrxslots, with_header=with_rx_header)
        self.reader = reader = LiteEthMACSRAMReader(depth, ntxslots, with_command=with_events)
        self.ev     = SharedIRQ(self.writer.ev, self.reader.ev)
        self.sink, self.source = self.writer.sink, self.reader.source

        # To MSI.
        self.rx_irq, self.tx_irq = writer.irq, reader.irq
        if with_events:
            self.events = events = LiteEthMACEvents(writer, reader, ntxslots, sys_clk_freq)
            self.rx_irq, self.tx_irq = events.rx_irq, events.tx_irq
