#
# This file is part of USB3-PIPE project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import unittest

from migen import *

from litex.gen import LiteXModule
from litex.gen.sim import run_simulation
from litex.soc.interconnect import stream

from usb3_pipe.gth_bringup import (GTHBringup, evaluate_gate0, evaluate_gate1_pattern,
    evaluate_gate1_loopback, lfps_burst_parameters, oob_sweep_plan, OOB_SWEEP_STEPS)

class FakeGTH:
    def __init__(self):
        for name in [
            "cplllock", "gtpowergood", "tx_done", "rx_done", "tx_active", "rx_active",
            "rx_cdrlock", "rx_resetdone", "tx_resetdone", "rx_idle", "rx_cdrhold",
            "tx_ready", "rx_ready",
        ]:
            setattr(self, name, Signal(name=name))
        self.rx_bufstatus = Signal(3)

class FakeSerDes(LiteXModule):
    """delay: loopback latency, with a transceiver that repeats its last word when sink is not valid
    (0: direct loopback)."""
    def __init__(self, delay=0):
        self.xcvr_name = "gth"
        self.gth = FakeGTH()
        self.sink   = stream.Endpoint([("data", 32), ("ctrl", 4)])
        self.source = stream.Endpoint([("data", 32), ("ctrl", 4)])
        for name in [
            "ready", "rx_idle", "rx_errors", "rx_decode_errors", "rx_polarity",
            "tx_idle", "tx_lfps", "rx_align", "rx_reset",
        ]:
            setattr(self, name, Signal(name=name))
        self.tx_pattern = Signal(20)
        # Loopback for the bring-up PRBS test.
        if delay:
            word = Signal(36)
            self.sync += If(self.sink.valid, word.eq(Cat(self.sink.data, self.sink.ctrl)))
            for _ in range(delay - 1):
                word_d = Signal(36)
                self.sync += word_d.eq(word)
                word = word_d
            self.comb += [
                self.source.valid.eq(1),
                Cat(self.source.data, self.source.ctrl).eq(word),
                self.sink.ready.eq(1),
            ]
            return
        self.comb += [
            self.source.valid.eq(self.sink.valid),
            self.source.data.eq(self.sink.data),
            self.source.ctrl.eq(self.sink.ctrl),
            self.sink.ready.eq(self.source.ready),
        ]

class DUT(LiteXModule):
    def __init__(self, delay=0):
        self.serdes = FakeSerDes(delay)
        self.submodules.bringup = GTHBringup(self.serdes, 125e6)

class TestGTHBringup(unittest.TestCase):
    def test_status_controls_counters_and_lfps(self):
        dut = DUT()
        serdes = dut.serdes
        gt     = serdes.gth
        br     = dut.bringup

        def generator():
            # Default controls.
            self.assertEqual((yield serdes.tx_idle), 1)
            self.assertEqual((yield serdes.rx_align), 1)

            # Status synchronization.
            yield gt.cplllock.eq(1)
            yield gt.gtpowergood.eq(1)
            yield gt.tx_done.eq(1)
            yield gt.rx_done.eq(1)
            yield gt.tx_active.eq(1)
            yield gt.rx_active.eq(1)
            yield gt.rx_cdrlock.eq(1)
            yield gt.tx_resetdone.eq(1)
            yield gt.rx_resetdone.eq(1)
            yield gt.tx_ready.eq(1)
            yield gt.rx_ready.eq(1)
            yield gt.rx_bufstatus.eq(0b101)
            yield serdes.ready.eq(1)
            yield br._rx_polarity.storage.eq(1)
            for _ in range(4):
                yield
            for name in [
                "serdes_ready", "cplllock", "gtpowergood", "tx_done", "rx_done",
                "tx_active", "rx_active", "tx_ready", "rx_ready", "rxcdrlock",
                "txresetdone", "rxresetdone", "rx_polarity",
            ]:
                self.assertEqual((yield getattr(br._status.fields, name)), 1, name)
            self.assertEqual((yield br._rxbufstatus.status), 0b101)

            # Counters and clear: raw idle high, filtered idle high, errors high.
            yield gt.rx_idle.eq(0)
            yield serdes.rx_idle.eq(0)
            yield serdes.rx_errors.eq(0)
            for _ in range(4):
                yield
            yield br._clear.re.eq(1)
            yield
            yield br._clear.re.eq(0)
            yield gt.rx_idle.eq(1)
            yield serdes.rx_idle.eq(1)
            yield serdes.rx_errors.eq(1)
            for _ in range(6):
                yield
            elec_cycles  = (yield br._rx_elecidle_cycles.status)
            idle_cycles  = (yield br._rx_idle_cycles.status)
            error_cycles = (yield br._rx_error_cycles.status)
            elec_edges   = (yield br._rx_elecidle_edges.status)
            idle_edges   = (yield br._rx_idle_edges.status)
            self.assertGreater(elec_cycles, 0)
            self.assertGreater(idle_cycles, 0)
            self.assertGreater(error_cycles, 0)
            self.assertEqual(elec_edges, 1)
            self.assertEqual(idle_edges, 1)
            yield br._clear.re.eq(1)
            yield
            yield br._clear.re.eq(0)
            yield
            self.assertEqual((yield br._rx_elecidle_cycles.status), 0)
            self.assertEqual((yield br._rx_idle_cycles.status), 0)
            self.assertEqual((yield br._rx_error_cycles.status), 0)

            # CDR hold select and RX polarity/reset controls.
            yield br._rx_cdrhold.storage.eq(1)
            yield br._rx_polarity.storage.eq(1)
            yield br._rx_reset.storage.eq(1)
            yield
            self.assertEqual((yield gt.rx_cdrhold), 1) # raw rx_idle still 1
            self.assertEqual((yield serdes.rx_polarity), 1)
            self.assertEqual((yield serdes.rx_reset), 1)
            yield br._rx_cdrhold.storage.eq(0)
            yield
            self.assertEqual((yield gt.rx_cdrhold), 0)

            # Forced LFPS square wave: 3-cycle half-period, pattern all-0/all-1.
            yield br._tx_idle.storage.eq(1)
            yield br._lfps_tx.storage.eq(1)
            yield
            self.assertEqual((yield serdes.tx_lfps), 1)
            self.assertEqual((yield serdes.tx_idle), 0)
            transitions = 0
            last = (yield serdes.tx_pattern) & 1
            for _ in range(60):
                yield
                pattern = (yield serdes.tx_pattern)
                self.assertIn(pattern, [0, 0xfffff])
                bit = pattern & 1
                if bit != last:
                    transitions += 1
                last = bit
            self.assertIn(transitions, [19, 20])

        run_simulation(dut, [generator()])

    def test_lfps_detectors(self):
        # Counters only with the detectors (same CSR map as before without).
        self.assertFalse(hasattr(DUT().bringup, "_rx_lfps_reset_events"))
        dut = DUT.__new__(DUT)
        LiteXModule.__init__(dut)
        dut.serdes = FakeSerDes()
        dut.serdes.gth.rx_lfps_det = det = Signal(3)
        dut.submodules.bringup = br = GTHBringup(dut.serdes, 125e6)

        def generator():
            for value in [0b001, 0b000, 0b001, 0b011, 0b000, 0b100, 0b000]:
                yield det.eq(value)
                for _ in range(3):
                    yield
            for name, count in [("reset", 2), ("u2_exit", 1), ("u3_wake", 1)]:
                self.assertEqual((yield getattr(br, f"_rx_lfps_{name}_events").status), count)
            yield br._clear.re.eq(1)
            yield
            yield br._clear.re.eq(0)
            yield
            self.assertEqual((yield br._rx_lfps_reset_events.status), 0)

        run_simulation(dut, [generator()])

    def test_prbs_loopback(self):
        dut = DUT()
        br = dut.bringup

        def generator():
            yield br._prbs_enable.storage.eq(1)
            for _ in range(800):
                yield
            tx_words = yield br._prbs_tx_words.status
            rx_words = yield br._prbs_rx_words.status
            packets  = yield br._prbs_rx_packets.status
            errors   = yield br._prbs_rx_errors.status
            self.assertGreater(tx_words, 0)
            self.assertGreater(rx_words, 0)
            self.assertGreater(packets, 0)
            self.assertEqual(errors, 0)
            yield br._prbs_enable.storage.eq(0)
            yield
            yield
            self.assertEqual((yield br._prbs_rx_words.status), 0)

        run_simulation(dut, [generator()])

    def test_prbs_restart_on_start_marker(self):
        # Generator stopped on a packet start marker: the transceiver repeats it, and the ones still
        # in flight at the restart are errors, unless COMs are sent before (run_gate1).
        def restart_errors(com):
            dut    = DUT(delay=30)
            br     = dut.bringup
            result = []

            def generator():
                # Find a start marker (same packets after each enable), then stop on it.
                yield br._prbs_enable.storage.eq(1)
                cycles = 0
                while cycles < 100 or not (yield dut.serdes.sink.first):
                    yield
                    cycles += 1
                yield br._prbs_enable.storage.eq(0)
                for _ in range(100):
                    yield
                yield br._prbs_enable.storage.eq(1)
                for _ in range(cycles - 1):
                    yield
                yield br._prbs_enable.storage.eq(0)
                yield
                self.assertEqual((yield dut.serdes.sink.first), 1)
                for _ in range(100):
                    yield
                yield br._com_enable.storage.eq(com)
                for _ in range(10):
                    yield
                yield br._com_enable.storage.eq(0)
                for _ in range(100):
                    yield
                yield br._prbs_enable.storage.eq(1)
                for _ in range(400):
                    yield
                self.assertGreater((yield br._prbs_rx_packets.status), 0)
                result.append((yield br._prbs_rx_errors.status))

            run_simulation(dut, [generator()])
            return result[0]

        self.assertGreater(restart_errors(com=0), 0)
        self.assertEqual(restart_errors(com=1), 0)

    def test_com_pattern_and_rx_history(self):
        dut = DUT()
        br = dut.bringup
        serdes = dut.serdes

        def generator():
            # COM alignment mode.
            yield br._com_enable.storage.eq(1)
            yield
            yield
            self.assertEqual((yield serdes.sink.data), 0xbcbcbcbc)
            self.assertEqual((yield serdes.sink.ctrl), 0xf)
            self.assertEqual((yield serdes.sink.valid), 1)
            # Pattern mode and frozen RX history.
            yield br._com_enable.storage.eq(0)
            yield br._pattern_enable.storage.eq(1)
            for _ in range(12):
                yield
            yield br._freeze.storage.eq(0)
            yield
            yield br._freeze.storage.eq(1)
            yield
            data = [(yield br._rx_hist0.status), (yield br._rx_hist1.status),
                    (yield br._rx_hist2.status), (yield br._rx_hist3.status)]
            ctrl = (yield br._rx_hist_ctrl.status)
            expected = {
                0xfbfbfbfb: 0xf,
                0x44332211: 0x0,
                0x88776655: 0x0,
                0xfdfdfdfd: 0xf,
            }
            self.assertEqual(set(data), set(expected))
            for i, word in enumerate(data):
                self.assertEqual((ctrl >> (4*i)) & 0xf, expected[word])

        run_simulation(dut, [generator()])

class TestGateHelpers(unittest.TestCase):
    def test_lfps_burst_parameters(self):
        self.assertEqual(lfps_burst_parameters(2.5, 3, 10.0), (0.0025, 3, 0.010))
        for bad in [(0, 1, 0), (-1, 1, 0), (1, 0, 0), (1, 1, -1)]:
            with self.assertRaises(ValueError):
                lfps_burst_parameters(*bad)

    def test_oob_sweep_plan(self):
        addrs = [0x0005, 0x0017, 0x0063, 0x0067, 0x0068, 0x008A, 0x0118, 0x0119]
        originals = {a: 0 for a in addrs}
        originals.update({0x0017: 0x02e2, 0x0063: 0xc0c0, 0x0068: 0x0300, 0x0118: 0x4003})
        plan = oob_sweep_plan(originals)
        self.assertEqual([name for name, _ in plan], [name for name, _ in OOB_SWEEP_STEPS])
        by_name = dict(plan)
        # baseline preserves original fields.
        base = by_name["wizard-default"]
        self.assertEqual(base[0x0063], 0xc0c0)
        self.assertEqual(base[0x0017], 0x02e2)
        # cumulative settings.
        raw = by_name["+usb_raw_elec=1"]
        self.assertEqual(raw[0x0118] & 0x8000, 0x8000)  # USB_MODE=1
        self.assertEqual(raw[0x0118] & 0x4000, 0x4000)  # ext_cntl still 1 before next row
        self.assertEqual(raw[0x0119] & 0x8000, 0x8000)  # RAW_ELEC=1
        p0 = by_name["+rxidle_p0_ctrl=0"]
        self.assertEqual(p0[0x0068] & 0x0100, 0)        # bit8 cleared, bit9 preserved
        self.assertEqual(p0[0x0068] & 0x0200, 0x0200)
        ext = by_name["+usb_ext_cntl=0"]
        self.assertEqual(ext[0x0118] & 0x4000, 0)
        delay = by_name["+delay_elec=1"]
        self.assertEqual(delay[0x0119] & 0x4000, 0x4000)
        cdr = by_name["+cdr_hold_during_eidle"]
        self.assertEqual(cdr[0x0067] & 0x0C00, 0x0C00)
        div10 = by_name["oobdivctl=10"]
        self.assertEqual(div10[0x0017] & 0x0180, 0x0100)
        self.assertEqual(div10[0x0017] & ~0x0180, 0x02e2 & ~0x0180)
        div00 = by_name["oobdivctl=00"]
        self.assertEqual(div00[0x0017] & 0x0180, 0x0000)
        self.assertEqual(len(plan), len(OOB_SWEEP_STEPS))

if __name__ == "__main__":
    unittest.main()
