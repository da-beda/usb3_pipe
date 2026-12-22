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
from migen.genlib.cdc import BusSynchronizer, MultiReg, PulseSynchronizer

from litex.gen import *

from litex.soc.interconnect.csr import CSR, CSRField, CSRStorage, CSRStatus

from usb3_pipe.compliance import CP0Checker
from usb3_pipe.prbs       import PRBSPacketGenerator, PRBSPacketChecker
from usb3_pipe.scrambling import ScramblerUnit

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

        # GTHE4 LFPS detectors events (GTHUSB3SerDes with_lfps_ports only).
        rx_lfps_det = getattr(gt, "rx_lfps_det", None)
        if rx_lfps_det is not None:
            self._rx_lfps_det = CSRStatus(3,
                description="GTHE4 LFPS detectors: Warm Reset (0), U2 exit (1), U3 wakeup (2).")
            self.comb += self._rx_lfps_det.status.eq(rx_lfps_det)
            for i, name in enumerate(["reset", "u2_exit", "u3_wake"]):
                events = CSRStatus(32, name=f"rx_lfps_{name}_events",
                    description=f"GTHE4 LFPS {name} detections (cleared by clear).")
                setattr(self, f"_rx_lfps_{name}_events", events)
                det_d = Signal()
                self.sync += [
                    det_d.eq(rx_lfps_det[i]),
                    If(self._clear.re,
                        events.status.eq(0)
                    ).Elif(rx_lfps_det[i] & ~det_d,
                        events.status.eq(events.status + 1)
                    )
                ]

        # Receiver detection on request (GTHUSB3SerDes with_rx_detect only).
        if getattr(serdes, "rx_detect_capable", False):
            self._rx_detect_start  = CSR()
            self._rx_detect_status = CSRStatus(fields=[
                CSRField("busy",      size=1, offset=0, description="Detection in progress."),
                CSRField("present",   size=1, offset=1, description="Receiver present."),
                CSRField("timed_out", size=1, offset=2, description="No answer from the GTH."),
            ])
            self._rx_detect_count = CSRStatus(32,
                description="Detections completed (cleared by clear).")
            self.sync += [
                If(self._rx_detect_start.re,
                    serdes.rx_detect.eq(1)
                ).Elif(serdes.rx_detect_done,
                    serdes.rx_detect.eq(0)
                ),
                If(self._clear.re,
                    self._rx_detect_count.status.eq(0)
                ).Elif(serdes.rx_detect_done,
                    self._rx_detect_count.status.eq(self._rx_detect_count.status + 1)
                ),
            ]
            self.comb += [
                self._rx_detect_status.fields.busy.eq(serdes.rx_detect),
                self._rx_detect_status.fields.present.eq(gt.rx_detector.present),
                self._rx_detect_status.fields.timed_out.eq(gt.rx_detector.timed_out),
            ]

        # Compliance pattern CP0 (GTHUSB3SerDes with_raw_rx only): checker on the raw RX words, TX
        # generator for a loopback self-test.
        with_cp0  = hasattr(gt, "rx_raw_data")
        cp0_tx    = Signal()
        cp0_rx    = Signal()
        cp0_value = Signal(32)
        if with_cp0:
            self._cp0_tx = CSRStorage(1, description="Send CP0 (scrambled D0.0, no SKP).")
            self._cp0_rx = CSRStorage(1, description="Check CP0: 8b/10b decoder and comma "
                                                     "alignment disabled.")
            self._cp0_status = CSRStatus(fields=[
                CSRField("locked",   size=1, offset=0, description="CP0 found."),
                CSRField("inverted", size=1, offset=1, description="Polarity inversion found."),
                CSRField("offset",   size=4, offset=4, description="Bit alignment found."),
            ])
            self.comb += [
                cp0_tx.eq(self._cp0_tx.storage),
                cp0_rx.eq(self._cp0_rx.storage),
                gt.rx_raw.eq(cp0_rx),
                serdes.tx_skp_enable.eq(~cp0_tx),
            ]
            self.cp0_unit = cp0_unit = ScramblerUnit(with_skp=False, with_com=False)
            self.comb += [
                cp0_unit.reset.eq(~cp0_tx),
                cp0_unit.ce.eq(serdes.sink.ready),
                cp0_value.eq(cp0_unit.value),
            ]
            self.cp0_checker = cp0_checker = ClockDomainsRenamer("rx")(CP0Checker())
            self.cp0_clear   = cp0_clear   = PulseSynchronizer("sys", "rx")
            self.specials += [
                MultiReg(cp0_checker.locked,   self._cp0_status.fields.locked),
                MultiReg(cp0_checker.inverted, self._cp0_status.fields.inverted),
                MultiReg(cp0_checker.offset,   self._cp0_status.fields.offset),
            ]
            self.comb += [
                cp0_clear.i.eq(self._clear.re),
                cp0_checker.clear.eq(cp0_clear.o),
                cp0_checker.enable.eq(gt.rx_raw_active),
                cp0_checker.data.eq(gt.rx_raw_data),
            ]
            for name, description in [
                ("words",       "CP0 words (4 symbols) checked."),
                ("errors",      "CP0 symbols with errors."),
                ("error_words", "CP0 words with errors."),
                ("losses",      "CP0 losses of lock."),
            ]:
                value = getattr(cp0_checker, name)
                csr   = CSRStatus(len(value), name=f"cp0_{name}", description=description)
                sync  = BusSynchronizer(len(value), "rx", "sys")
                self.submodules += sync
                self.comb += [sync.i.eq(value), csr.status.eq(sync.o)]
                setattr(self, f"_cp0_{name}", csr)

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
            serdes.rx_align.eq((self._rx_align.storage & ~cp0_rx) if with_cp0 else
                self._rx_align.storage),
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

        # CP0 takes the place of the other TX patterns.
        tx_valid = serdes.sink.valid
        tx_data  = serdes.sink.data
        tx_ctrl  = serdes.sink.ctrl
        if with_cp0:
            tx_valid = Signal()
            tx_data  = Signal(32)
            tx_ctrl  = Signal(4)
            self.comb += [
                serdes.sink.valid.eq(tx_valid | cp0_tx),
                serdes.sink.data.eq(Mux(cp0_tx, cp0_value, tx_data)),
                serdes.sink.ctrl.eq(Mux(cp0_tx, 0, tx_ctrl)),
            ]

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
            tx_valid.eq(Mux(com_enable, 1,
                Mux(pattern_enable, 1, Mux(prbs_enable, 1, prbs_valid)))),
            tx_data.eq(Mux(com_enable, Constant(0xbcbcbcbc, 32),
                Mux(pattern_enable, pattern_data,
                Mux(prbs_valid, prbs_gen.source.data, 0)))),
            tx_ctrl.eq(Mux(com_enable, Constant(0xf, 4),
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

# Gate 0/Gate 1 regression helpers (pure validation, unit-testable) ---------------------------------

PATTERN_WORDS = [0xfbfbfbfb, 0x44332211, 0x88776655, 0xfdfdfdfd]
PATTERN_CTRL  = [0x0f,       0x00,       0x00,       0x0f]
GATE0_READY_FIELDS = [
    "serdes_ready", "cplllock", "gtpowergood", "tx_done", "rx_done",
    "tx_active", "rx_active", "tx_ready", "rx_ready",
    "txresetdone", "rxresetdone",
]


def _check(name, ok, detail=""):
    return {"check": name, "pass": bool(ok), "detail": str(detail)}


def evaluate_gate0(status, oob, sys_clk_freq=125e6, freq_tol=0.02):
    """Validate Gate 0 (power-good, CPLL, reset, clocks, OOB DRP)."""
    checks = []
    st = status.get("status", {})
    for name in GATE0_READY_FIELDS:
        checks.append(_check(f"status.{name}=1", st.get(name) == 1, st.get(name)))
    # Note: with no RX signal (idle) the hard decoder may flag arbitrary 'rx_errors' /
    # 'rx_decode_errors'; those are validated in Gate 1 with near-PCS loopback.  Gate 0 is
    # about power-good, reset, clocks and OOB DRP.
    expected = sys_clk_freq / 10.0  # FreqMeter gate = sys_clk_freq/10 sys cycles
    freq = status.get("freq", {})
    for key in ("tx_hz", "rx_hz"):
        val = freq.get(key, 0)
        checks.append(_check(f"{key} ~ {expected:.0f} (±{freq_tol*100:.1f}%)",
                             abs(val - expected) <= expected * freq_tol, val))
    checks.append(_check("oob-check pass", bool(oob.get("pass")),
                         "; ".join(f"{c['check']}={c['pass']}" for c in oob.get("checks", []))))
    return {"pass": all(c["pass"] for c in checks), "checks": checks,
            "info": {"rx_errors": st.get("rx_errors"), "rx_decode_errors": st.get("rx_decode_errors"),
                     "rxcdrlock": st.get("rxcdrlock"), "rx_idle": st.get("rx_idle"),
                     "rx_elecidle": st.get("rx_elecidle")}}


def evaluate_gate1_pattern(hist_words, hist_ctrl):
    """Validate the 4 captured RX words/ctrl against the fixed pattern cycle.

    hist_words is newest -> oldest (rx_hist0..3); hist_ctrl nibble i belongs to hist_words[i].
    """
    checks = []
    words = [int(w) & 0xffffffff for w in hist_words]
    ctrl = int(hist_ctrl) & 0xffff
    nibbles = [(ctrl >> (4 * i)) & 0xf for i in range(4)]
    checks.append(_check("4 RX words captured", len(words) == 4, len(words)))
    checks.append(_check("word set matches pattern", set(words) == set(PATTERN_WORDS),
                         [hex(w) for w in words]))
    chrono = list(reversed(words))
    rotations = [PATTERN_WORDS[r:] + PATTERN_WORDS[:r] for r in range(4)]
    checks.append(_check("chronological order is cyclic pattern rotation", chrono in rotations,
                         [hex(w) for w in chrono]))
    bad_ctrl = []
    for i, w in enumerate(words):
        if w in PATTERN_WORDS:
            exp = PATTERN_CTRL[PATTERN_WORDS.index(w)]
            if nibbles[i] != exp:
                bad_ctrl.append(f"hist{i}: word 0x{w:08x} ctrl 0x{nibbles[i]:x} != 0x{exp:x}")
        else:
            bad_ctrl.append(f"hist{i}: unknown word 0x{w:08x}")
    checks.append(_check("K/data control nibbles preserved", not bad_ctrl, "; ".join(bad_ctrl)))
    return {"pass": all(c["pass"] for c in checks), "checks": checks,
            "hist_words": [hex(w) for w in words], "hist_ctrl": f"0x{ctrl:04x}",
            "hist_ctrl_nibbles": [f"0x{n:x}" for n in nibbles]}


def evaluate_gate1_loopback(status, min_words=1000):
    """Validate near-PCS PRBS packet loopback and hard decoder error counters."""
    checks = []
    st = status.get("status", {})
    prbs = status.get("prbs", {})
    errs = status.get("rx_errors", {})
    checks.append(_check("status.rx_errors=0", st.get("rx_errors") == 0, st.get("rx_errors")))
    checks.append(_check("status.rx_decode_errors=0", st.get("rx_decode_errors") == 0,
                         st.get("rx_decode_errors")))
    checks.append(_check(f"prbs tx_words >= {min_words}", prbs.get("tx_words", 0) >= min_words,
                         prbs.get("tx_words")))
    checks.append(_check(f"prbs rx_words >= {min_words}", prbs.get("rx_words", 0) >= min_words,
                         prbs.get("rx_words")))
    checks.append(_check("prbs rx_packets > 0", prbs.get("rx_packets", 0) > 0, prbs.get("rx_packets")))
    checks.append(_check("prbs rx_errors = 0", prbs.get("rx_errors", -1) == 0, prbs.get("rx_errors")))
    for name in ("decoder_invalid", "code_invalid", "disparity", "bursts"):
        checks.append(_check(f"hard decoder {name}=0", errs.get(name, -1) == 0, errs.get(name)))
    checks.append(_check("hard decoder max_good_run > 0", errs.get("max_good_run", 0) > 0,
                         errs.get("max_good_run")))
    return {"pass": all(c["pass"] for c in checks), "checks": checks,
            "prbs": prbs, "rx_errors": errs}


def evaluate_cp0(first, last, stopped=None, min_words=1000):
    """Validate a CP0 measurement from two checker status (stopped: status without CP0, loopback)."""
    checks = [
        _check("locked", first["locked"] == 1 and last["locked"] == 1, last["locked"]),
        _check(f"words >= {min_words}, counting", last["words"] - first["words"] >= min_words,
            last["words"]),
        _check("errors = 0", last["errors"] == 0, last["errors"]),
        _check("losses = 0", last["losses"] == 0, last["losses"]),
    ]
    if stopped is not None:
        checks.append(_check("not locked without CP0",
            stopped["locked"] == 0 and stopped["words"] == 0, stopped["locked"]))
    symbols = 4*last["words"]
    return {"pass": all(c["pass"] for c in checks), "checks": checks,
        "symbol_error_ratio": last["errors"]/symbols if symbols else None}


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

# Gate 2/3 bench helpers (pure, unit-testable) ------------------------------------------------------

# Cumulative OOB/LFPS characterization sweep from docs/workarounds/gth-oob-lfps-primitive.md.
# Each entry: (label, list of (addr, mask, value) RMW operations applied on top of the previous row).
OOB_SWEEP_STEPS = [
    ("wizard-default",        []),
    ("usb_mode=1",            [(0x0118, 0x8000, 0x8000)]),
    ("+usb_raw_elec=1",       [(0x0119, 0x8000, 0x8000)]),
    ("+rxidle_p0_ctrl=0",     [(0x0068, 0x0100, 0x0000)]),
    ("+usb_ext_cntl=0",       [(0x0118, 0x4000, 0x0000)]),
    ("+delay_elec=1",         [(0x0119, 0x4000, 0x4000)]),
    ("+cdr_hold_during_eidle",[(0x0067, 0x0C00, 0x0C00)]),
    ("oobdivctl=10",          [(0x0017, 0x0180, 0x0100)]),
    ("oobdivctl=00",          [(0x0017, 0x0180, 0x0000)]),
]


def lfps_burst_parameters(pulse_ms, count, gap_ms):
    """Validate LFPS burst timing; returns (pulse_s, count, gap_s)."""
    if not (pulse_ms > 0):
        raise ValueError("pulse_ms must be > 0")
    if count < 1:
        raise ValueError("count must be >= 1")
    if gap_ms < 0:
        raise ValueError("gap_ms must be >= 0")
    return pulse_ms / 1000.0, int(count), gap_ms / 1000.0


def oob_sweep_plan(originals, steps=OOB_SWEEP_STEPS):
    """Compute cumulative register values for the Gate-3 OOB/LFPS DRP sweep.

    Returns [(label, {addr: value})] starting from a copy of originals; each
    step applies (value & mask) into the selected bits and leaves others intact.
    """
    regs = {addr: int(val) & 0xffff for addr, val in originals.items()}
    plan = []
    for label, changes in steps:
        for addr, mask, value in changes:
            if addr not in regs:
                raise KeyError(f"OOB sweep touches unread register 0x{addr:03x}")
            regs[addr] = (regs[addr] & ~mask) | (value & mask)
        plan.append((label, dict(regs)))
    return plan
