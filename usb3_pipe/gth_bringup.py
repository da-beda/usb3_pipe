#
# This file is part of USB3-PIPE project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""GTH USB3 bring-up/debug CSRs (serdes-only mode).

Exposes raw GTH/SerDes status, reset/ready/LFPS/CDR-hold controls, a forced LFPS square-wave
generator (same 3-cycle half-period quantization as LFPSUnit), near-end PRBS packet loopback
testing and sys-clock RX electrical-idle/error counters for LFPS characterization on hardware.
"""

from migen import *
from migen.genlib.cdc import MultiReg

from litex.gen import *

from litex.soc.interconnect.csr import CSR, CSRField, CSRStorage, CSRStatus

from usb3_pipe.prbs import PRBSPacketGenerator, PRBSPacketChecker

class GTHBringup(LiteXModule):
    """GTH SerDes bring-up module (serdes-only target, no USB3PHY/LTSSM required)."""
    def __init__(self, serdes, sys_clk_freq):
        assert serdes.xcvr_name == "gth"
        gt = serdes.gth

        # Status (sys domain).
        self._status = CSRStatus(fields=[
            CSRField("serdes_ready",     size=1, offset=0,
                description="SerDes TX/RX ready (reset done & user clocks active)."),
            CSRField("cplllock",         size=1, offset=1,
                description="GTH CPLL lock."),
            CSRField("gtpowergood",      size=1, offset=2,
                description="GTH delayed power-good."),
            CSRField("tx_done",          size=1, offset=3,
                description="GT Wizard reset controller TX done."),
            CSRField("rx_done",          size=1, offset=4,
                description="GT Wizard reset controller RX done."),
            CSRField("tx_active",        size=1, offset=5,
                description="TX user clock active."),
            CSRField("rx_active",        size=1, offset=6,
                description="RX user clock active."),
            CSRField("tx_ready",         size=1, offset=7,
                description="SerDes tx_ready (synchronized)."),
            CSRField("rx_ready",         size=1, offset=8,
                description="SerDes rx_ready (synchronized)."),
            CSRField("rxcdrlock",        size=1, offset=9,
                description="GTH RX CDR lock."),
            CSRField("txresetdone",      size=1, offset=10,
                description="GTH TX reset done."),
            CSRField("rxresetdone",      size=1, offset=11,
                description="GTH RX reset done."),
            CSRField("rx_elecidle",      size=1, offset=12,
                description="Raw GTH RX electrical idle (OOB detector output)."),
            CSRField("rx_idle",          size=1, offset=13,
                description="Filtered SerDes rx_idle."),
            CSRField("rx_errors",        size=1, offset=14,
                description="SerDes RX errors (monitor/hold)."),
            CSRField("rx_decode_errors", size=1, offset=15,
                description="SerDes RX decode errors only."),
            CSRField("rx_polarity",      size=1, offset=16,
                description="RX polarity inversion."),
        ])
        self._rxbufstatus = CSRStatus(3,
            description="GTH RX elastic buffer status (raw).")

        # LFPS/RX characterization counters (sys cycles, cleared by clear).
        self._clear = CSR()
        self._rx_elecidle_cycles = CSRStatus(32,
            description="Sys cycles with raw rx_elecidle high.")
        self._rx_elecidle_edges = CSRStatus(32,
            description="Raw rx_elecidle transitions.")
        self._rx_idle_cycles = CSRStatus(32,
            description="Sys cycles with filtered rx_idle high.")
        self._rx_idle_edges = CSRStatus(32,
            description="Filtered rx_idle transitions.")
        self._rx_error_cycles = CSRStatus(32,
            description="Sys cycles with serdes.rx_errors high.")

        # Controls.
        self._tx_idle = CSRStorage(1, reset=1,
            description="Force TX electrical idle (1=idle; forced low while lfps_tx=1).")
        self._lfps_tx = CSRStorage(1,
            description="Force LFPS square wave on TX (~20.8MHz at 125MHz sys).")
        self._rx_cdrhold = CSRStorage(1,
            description="Tie GTH RXCDRHOLD to raw rx_idle (0=tie low).")
        self._rx_align = CSRStorage(1, reset=1,
            description="Enable GTH RX comma alignment (rxp/rxmcommaalignen).")
        self._rx_polarity = CSRStorage(1,
            description="Invert GTH RX polarity.")
        self._rx_reset = CSRStorage(1,
            description="Assert GTH RX reset/re-initialization (level).")

        # PRBS packet loopback test (uses the USB3 TX/RX datapaths + hard 8b/10b + GTH loopback).
        self._prbs_enable = CSRStorage(1,
            description="Enable PRBS packet generator/checker on SerDes sink/source.")
        self._prbs_tx_words = CSRStatus(32,
            description="PRBS data words sent.")
        self._prbs_rx_words = CSRStatus(32,
            description="PRBS data words checked.")
        self._prbs_rx_packets = CSRStatus(32,
            description="PRBS packets received.")
        self._prbs_rx_errors = CSRStatus(32,
            description="PRBS errors.")

        # Fixed pattern / RX history capture for hardware bring-up diagnostics.
        self._com_enable = CSRStorage(1,
            description="Drive COM (K28.5 x4) alignment words on TX sink.")
        self._pattern_enable = CSRStorage(1,
            description="Send fixed 4-word test pattern on TX sink (K27.7/data/data/K29.7).")
        self._freeze = CSRStorage(1,
            description="Freeze the last 4 RX words/control capture.")
        self._rx_hist0 = CSRStatus(32, description="Captured RX word 0 (newest).")
        self._rx_hist1 = CSRStatus(32, description="Captured RX word 1.")
        self._rx_hist2 = CSRStatus(32, description="Captured RX word 2.")
        self._rx_hist3 = CSRStatus(32, description="Captured RX word 3 (oldest).")
        self._rx_hist_ctrl = CSRStatus(16,
            description="Captured RX control nibbles (word0 [3:0] .. word3 [15:12]).")

        # # #

        # Synchronize raw GT statuses into sys.
        cplllock_s     = Signal()
        gtpowergood_s  = Signal()
        tx_done_s      = Signal()
        rx_done_s      = Signal()
        tx_active_s    = Signal()
        rx_active_s    = Signal()
        rxcdrlock_s    = Signal()
        txresetdone_s  = Signal()
        rxresetdone_s  = Signal()
        rx_elecidle_s  = Signal()
        rxbufstatus_s  = Signal(3)
        self.rx_elecidle_s = rx_elecidle_s
        self.specials += [
            MultiReg(gt.cplllock,      cplllock_s),
            MultiReg(gt.gtpowergood,   gtpowergood_s),
            MultiReg(gt.tx_done,       tx_done_s),
            MultiReg(gt.rx_done,       rx_done_s),
            MultiReg(gt.tx_active,     tx_active_s),
            MultiReg(gt.rx_active,     rx_active_s),
            MultiReg(gt.rx_cdrlock,    rxcdrlock_s),
            MultiReg(gt.tx_resetdone,  txresetdone_s),
            MultiReg(gt.rx_resetdone,  rxresetdone_s),
            MultiReg(gt.rx_idle,       rx_elecidle_s, reset=1),
            MultiReg(gt.rx_bufstatus,  rxbufstatus_s),
        ]
        self.comb += [
            self._status.fields.serdes_ready.eq(serdes.ready),
            self._status.fields.cplllock.eq(cplllock_s),
            self._status.fields.gtpowergood.eq(gtpowergood_s),
            self._status.fields.tx_done.eq(tx_done_s),
            self._status.fields.rx_done.eq(rx_done_s),
            self._status.fields.tx_active.eq(tx_active_s),
            self._status.fields.rx_active.eq(rx_active_s),
            self._status.fields.tx_ready.eq(gt.tx_ready),
            self._status.fields.rx_ready.eq(gt.rx_ready),
            self._status.fields.rxcdrlock.eq(rxcdrlock_s),
            self._status.fields.txresetdone.eq(txresetdone_s),
            self._status.fields.rxresetdone.eq(rxresetdone_s),
            self._status.fields.rx_elecidle.eq(rx_elecidle_s),
            self._status.fields.rx_idle.eq(serdes.rx_idle),
            self._status.fields.rx_errors.eq(serdes.rx_errors),
            self._status.fields.rx_decode_errors.eq(serdes.rx_decode_errors),
            self._status.fields.rx_polarity.eq(serdes.rx_polarity),
            self._rxbufstatus.status.eq(rxbufstatus_s),
        ]

        # Counters.
        raw_d  = Signal()
        idle_d = Signal()
        elec_cycles  = Signal(32)
        elec_edges   = Signal(32)
        idle_cycles  = Signal(32)
        idle_edges   = Signal(32)
        error_cycles = Signal(32)
        self.sync += [
            raw_d.eq(rx_elecidle_s),
            idle_d.eq(serdes.rx_idle),
            If(self._clear.re,
                elec_cycles.eq(0),
                elec_edges.eq(0),
                idle_cycles.eq(0),
                idle_edges.eq(0),
                error_cycles.eq(0),
            ).Else(
                If(rx_elecidle_s, elec_cycles.eq(elec_cycles + 1)),
                If(rx_elecidle_s != raw_d, elec_edges.eq(elec_edges + 1)),
                If(serdes.rx_idle, idle_cycles.eq(idle_cycles + 1)),
                If(serdes.rx_idle != idle_d, idle_edges.eq(idle_edges + 1)),
                If(serdes.rx_errors, error_cycles.eq(error_cycles + 1)),
            )
        ]
        self.comb += [
            self._rx_elecidle_cycles.status.eq(elec_cycles),
            self._rx_elecidle_edges.status.eq(elec_edges),
            self._rx_idle_cycles.status.eq(idle_cycles),
            self._rx_idle_edges.status.eq(idle_edges),
            self._rx_error_cycles.status.eq(error_cycles),
        ]

        # LFPS forced square wave (3 sys cycles per half-period = ~20.8MHz at 125MHz).
        lfps_clk = Signal()
        lfps_cnt = Signal(max=3)
        self.sync += If(~self._lfps_tx.storage,
            lfps_cnt.eq(0),
            lfps_clk.eq(0),
        ).Else(
            If(lfps_cnt == 2,
                lfps_cnt.eq(0),
                lfps_clk.eq(~lfps_clk),
            ).Else(
                lfps_cnt.eq(lfps_cnt + 1),
            )
        )

        # Controls.
        self.comb += [
            serdes.tx_idle.eq(self._tx_idle.storage & ~self._lfps_tx.storage),
            serdes.tx_lfps.eq(self._lfps_tx.storage),
            serdes.tx_pattern.eq(Mux(self._lfps_tx.storage,
                Replicate(lfps_clk, 20), Constant(0, 20))),
            serdes.rx_align.eq(self._rx_align.storage),
            serdes.rx_polarity.eq(self._rx_polarity.storage),
            serdes.rx_reset.eq(self._rx_reset.storage),
            gt.rx_cdrhold.eq(self._rx_cdrhold.storage & gt.rx_idle),
        ]

        # PRBS packet / fixed pattern loopback test.
        prbs_gen = ResetInserter()(PRBSPacketGenerator(data_width=32))
        prbs_chk = ResetInserter()(PRBSPacketChecker(data_width=32))
        self.submodules += prbs_gen, prbs_chk
        prbs_enable = self._prbs_enable.storage
        pattern_enable = self._pattern_enable.storage
        com_enable = self._com_enable.storage

        # Fixed pattern: K27.7 marker, 0x44332211, 0x88776655, K29.7 marker.
        pattern_idx = Signal(2)
        pattern_data = Signal(32)
        pattern_ctrl = Signal(4)
        self.sync += If(pattern_enable & serdes.sink.ready,
            pattern_idx.eq(pattern_idx + 1),
        ).Elif(~pattern_enable,
            pattern_idx.eq(0),
        )
        self.comb += [
            pattern_data.eq(Array([
                Constant(0xfbfbfbfb, 32),
                Constant(0x44332211, 32),
                Constant(0x88776655, 32),
                Constant(0xfdfdfdfd, 32),
            ])[pattern_idx]),
            pattern_ctrl.eq(Array([
                Constant(0xf, 4),
                Constant(0x0, 4),
                Constant(0x0, 4),
                Constant(0xf, 4),
            ])[pattern_idx]),
        ]

        # RX history capture (last 4 sys-domain RX words).
        rx_hist_data = [Signal(32, name=f"rx_hist_data{i}") for i in range(4)]
        rx_hist_ctrl = [Signal(4,  name=f"rx_hist_ctrl{i}") for i in range(4)]
        self.sync += If(~self._freeze.storage,
            rx_hist_data[0].eq(serdes.source.data),
            rx_hist_ctrl[0].eq(serdes.source.ctrl),
        )
        for i in range(1, 4):
            self.sync += If(~self._freeze.storage,
                rx_hist_data[i].eq(rx_hist_data[i-1]),
                rx_hist_ctrl[i].eq(rx_hist_ctrl[i-1]),
            )

        prbs_valid = prbs_gen.source.valid
        self.comb += [
            prbs_gen.reset.eq(~prbs_enable),
            prbs_chk.reset.eq(~prbs_enable),
            prbs_gen.enable.eq(prbs_enable),
            prbs_chk.enable.eq(prbs_enable),
            # The GTH wrapper does not gate TX on sink.valid: drive Logical Idle (zeros)
            # between PRBS packets when the generator has no valid word.
            serdes.sink.valid.eq(Mux(com_enable, 1,
                Mux(pattern_enable, 1, Mux(prbs_enable, 1, prbs_valid)))),
            serdes.sink.data.eq(Mux(com_enable, Constant(0xbcbcbcbc, 32),
                Mux(pattern_enable, pattern_data,
                Mux(prbs_valid, prbs_gen.source.data, 0)))),
            serdes.sink.ctrl.eq(Mux(com_enable, Constant(0xf, 4),
                Mux(pattern_enable, pattern_ctrl,
                Mux(prbs_valid, prbs_gen.source.ctrl, 0)))),
            serdes.sink.first.eq(Mux(com_enable, 0,
                Mux(pattern_enable, 0, Mux(prbs_valid, prbs_gen.source.first, 0)))),
            serdes.sink.last.eq(Mux(com_enable, 0,
                Mux(pattern_enable, 0, Mux(prbs_valid, prbs_gen.source.last, 0)))),
            prbs_gen.source.ready.eq(serdes.sink.ready & ~pattern_enable & ~com_enable),
            serdes.source.connect(prbs_chk.sink),
            self._prbs_tx_words.status.eq(prbs_gen.words),
            self._prbs_rx_words.status.eq(prbs_chk.words),
            self._prbs_rx_packets.status.eq(prbs_chk.packets),
            self._prbs_rx_errors.status.eq(prbs_chk.errors),
            self._rx_hist0.status.eq(rx_hist_data[0]),
            self._rx_hist1.status.eq(rx_hist_data[1]),
            self._rx_hist2.status.eq(rx_hist_data[2]),
            self._rx_hist3.status.eq(rx_hist_data[3]),
            self._rx_hist_ctrl.status.eq(Cat(*rx_hist_ctrl)),
        ]

def gth_bringup_analyzer_signals(bringup, serdes):
    """LiteScope probes for the GTH serdes-only bring-up mode (sys clock domain)."""
    gt = serdes.gth
    return [
        serdes.ready, serdes.rx_idle, serdes.rx_errors,
        bringup.rx_elecidle_s,
        serdes.tx_idle, serdes.tx_lfps, serdes.tx_pattern,
        gt.tx_done, gt.rx_done, gt.tx_active, gt.rx_active,
        gt.cplllock, gt.gtpowergood, gt.rx_cdrlock, gt.rx_bufstatus,
        serdes.sink.valid, serdes.sink.data, serdes.sink.ctrl,
        serdes.source.valid, serdes.source.data, serdes.source.ctrl,
    ]
