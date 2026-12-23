#
# This file is part of USB3-PIPE project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import random
import unittest

from itertools import product

from migen import *
from migen.fhdl.specials import Instance
from migen.fhdl.tools import list_targets
from migen.genlib.cdc import MultiReg
from migen.genlib.resetsync import AsyncResetSynchronizer

from litex.build.xilinx import XilinxUSPPlatform
from litex.gen import LiteXModule
from litex.gen.sim import run_simulation
from litex.soc.interconnect import stream

from usb3_pipe.coding   import encode_8b10b
from usb3_pipe.common   import K
from usb3_pipe.datapath import RXErrorSubstitution
from usb3_pipe        import GTHUSB3SerDes, USB3PHY
from usb3_pipe.debug  import USB3PHYDebug, USB3SerDesDebug
from usb3_pipe.gth_bringup import GTHBringup
from usb3_pipe.serdes import GTH4Hard8b10b, GTHRXDetect, GTHSelfTest, GTHTXControl

# Helpers ------------------------------------------------------------------------------------------

def _pads(*names):
    return Record([(name, 1) for name in names])

def _instance(fragment, of):
    instances = [s for s in fragment.specials if isinstance(s, Instance) and s.of == of]
    assert len(instances) == 1
    return instances[0]

def _input(instance, name):
    for item in instance.items:
        if isinstance(item, Instance.Input) and item.name == name:
            return item.expr
    raise KeyError(name)

# GTH hard-8b10b SerDes ----------------------------------------------------------------------------

class TestGTHTXControl(unittest.TestCase):
    def simulate(self, tx_clock, commands):
        dut = Module()
        dut.clock_domains.cd_sys = ClockDomain("sys")
        dut.clock_domains.cd_tx  = ClockDomain("tx")
        dut.submodules.control = control = GTHTXControl()

        # Tuple order is electrical idle, raw bypass, LFPS level.
        observed = []
        def drive():
            for (idle, raw, level), length, restart in commands:
                yield dut.cd_tx.rst.eq(restart)
                yield control.ready.eq(not restart)
                yield control.idle.eq(idle)
                yield control.bypass.eq(raw)
                yield control.level.eq(level)
                for _ in range(length):
                    yield
            for _ in range(28):
                yield

        @passive
        def monitor():
            while True:
                observed.append(((yield control.idle_tx), (yield control.raw_tx),
                                 (yield control.bit_tx)))
                yield

        # The LiteX common-reset FIFO aliases two clock domains internally.
        # The simulator needs edges on the aliases as well as on the parent clocks.
        uid = control.events.duid
        clocks = {"sys": 100, "tx": tx_clock, f"from{uid}": 100, f"to{uid}": tx_clock}
        run_simulation(dut, {"sys": drive(), "tx": monitor()}, clocks=clocks)
        return observed

    def test_idle_lfps_data(self):
        from itertools import groupby

        idle, data = (1, 0, 0), (0, 0, 0)
        low, high  = (0, 1, 0), (0, 1, 1)
        burst = [low, high] * 64
        commands = [(idle, 10, False)]
        commands += [(mode, 3, False) for mode in burst]
        commands += [(idle, 9, False), (low, 3, False), (high, 3, False), (data, 16, False)]
        for clock in [(100, 0), (100, 37), (98, 21), (102, 43)]:
            with self.subTest(clock=clock):
                runs = [(mode, len(list(words))) for mode, words in
                        groupby(self.simulate(clock, commands))]
                # Electrical idle ends 3 words before the bursts (lead) and begins with their end.
                lead     = data
                expected = [idle, lead] + burst + [idle, lead, low, high, data]
                self.assertEqual([mode for mode, _ in runs], expected)
                self.assertEqual([n for _, n in runs][1], 3)
                self.assertEqual([n for _, n in runs][len(burst) + 3], 3)
                # Same-rate clocks keep 3 words per half-period at any fixed phase.
                if clock[0] == 100:
                    self.assertTrue(all(n == 3 for mode, n in runs if mode[1]))

    def test_short_idle_is_dropped(self):
        # No room to start the transmitter again within an electrical idle shorter than lead.
        idle, low, high = (1, 0, 0), (0, 1, 0), (0, 1, 1)
        commands = [(low, 20, False), (idle, 2, False), (high, 20, False), (idle, 8, False),
                    (low, 8, False)]
        waveform = self.simulate((100, 25), commands)
        start    = next(i for i, mode in enumerate(waveform) if not mode[0])
        idles    = [mode[0] for mode in waveform[start:]]
        self.assertEqual(sum(idles), 8 - 3)

    def test_restart_during_lfps(self):
        from itertools import groupby

        idle, data = (1, 0, 0), (0, 0, 0)
        low, high  = (0, 1, 0), (0, 1, 1)
        # Flush a queued transition. The final mode is already present before
        # restart ends and must be sampled even without another sys transition.
        commands = [(low, 14, False), (high, 1, False), (low, 12, True),
                    (low, 15, False), (data, 16, False)]
        waveform = self.simulate((100, 25), commands)
        self.assertEqual([mode for mode, _ in groupby(waveform)],
            [idle, data, low, idle, data, low, data])

    def test_idle_lfps_data_at_wizard_inputs(self):
        # Exercise the actual wrapper up to the hard IP pins. Model only the
        # Wizard's ready indications and clock edges, never the analog lane.
        dut = GTH4Hard8b10b(Signal(), 125e6, Signal(), _pads("p", "n"), _pads("p", "n"))
        dut.clock_domains.cd_sys = ClockDomain("sys")
        fragment = dut.get_fragment()
        ip = _instance(fragment, "gth_usb3_hard8b10b")
        fragment.specials.remove(ip)
        ports = [_input(ip, name) for name in (
            "txelecidle_in", "tx8b10bbypass_in", "gtwiz_userdata_tx_in",
            "txctrl0_in", "txctrl1_in", "txctrl2_in")]
        observed = []

        def drive():
            yield dut.tx_idle.eq(1)
            yield dut.sink.data.eq(0x76543210)
            yield dut.sink.ctrl.eq(5)
            for pin in ip.items:
                if pin.name in ("gtwiz_userclk_tx_active_out", "gtwiz_reset_tx_done_out"):
                    yield pin.expr.eq(1)
            for _ in range(24):
                yield
            yield dut.tx_idle.eq(0)
            yield dut.tx_produce_pattern.eq(1)
            for level in (1, 0, 1, 0):
                yield dut.tx_pattern.eq(level)
                for _ in range(3):
                    yield
            yield dut.tx_produce_pattern.eq(0)
            for _ in range(16):
                yield

        @passive
        def monitor():
            while True:
                word = []
                for port in ports:
                    word.append((yield port))
                observed.append(tuple(word))
                yield

        uid = dut.tx_control.events.duid
        clocks = {"sys": 100, "rx": 100, "rx_status": 100, "tx": (100, 25), "tx_status": (100, 25),
                  f"from{uid}": 100, f"to{uid}": (100, 25)}
        run_simulation(fragment, {"sys": drive(), "tx": monitor()}, clocks=clocks)
        high = (0, 15, 0xffffffff, 15, 15, 0)
        low  = (0, 15, 0, 0, 0, 0)
        data = (0, 0, 0x76543210, 0, 0, 5)
        first = next(i for i, word in enumerate(observed) if word[1])
        # The GT does not transmit the first 3 words after an electrical idle.
        self.assertEqual([word[0] for word in observed[first-4:first]], [1, 0, 0, 0])
        self.assertGreaterEqual(first, 24)
        self.assertEqual(observed[first:first+12], ([high]*3 + [low]*3)*2)
        self.assertEqual(set(observed[first+12:]), {data})


class TestGTHRXDetect(unittest.TestCase):
    def simulate(self, answers, ready_drop=None, clocks={"sys": 100, "tx": (98, 21), "rx": (103, 47)}):
        """Run one detection per answer: True/False (receiver) or None (no PHYSTATUS). GTH model:
        also a PHYSTATUS pulse with RXSTATUS = 0 at each power state change."""
        dut = Module()
        for name in clocks:
            setattr(dut.clock_domains, f"cd_{name}", ClockDomain(name))
        dut.submodules.detector = detector = GTHRXDetect(125e6, power_time=60/125e6, timeout_time=100/125e6)
        results, samples, state = [], [], {}

        def drive():
            yield detector.ready.eq(1)
            for i, answer in enumerate(answers):
                state["answer"] = answer
                yield detector.request.eq(1)
                yield
                for n in range(1000):
                    if ready_drop is not None:
                        yield detector.ready.eq(n not in ready_drop)
                    if (yield detector.done):
                        break
                    yield
                self.assertEqual((yield detector.done), 1)
                results.append(((yield detector.present), (yield detector.timed_out), n))
                yield detector.request.eq(0)
                yield
                self.assertEqual((yield detector.done), 0)
                for _ in range(10):
                    yield

        @passive
        def gth():
            power_d, detect_d, events = 0, 0, []
            while True:
                power, detect = (yield detector.txpd), (yield detector.txdetectrx)
                samples.append((power, detect))
                if power != power_d:
                    events.append([12, 0b000])
                if detect and not detect_d and state["answer"] is not None:
                    events.append([20, 0b011 if state["answer"] else 0b000])
                power_d, detect_d = power, detect
                pulses = [status for delay, status in events if delay == 0]
                events = [[delay - 1, status] for delay, status in events if delay]
                yield detector.phystatus.eq(bool(pulses))
                yield detector.rxstatus.eq(pulses[0] if pulses else 0)
                yield

        run_simulation(dut, {"sys": drive(), "rx": gth()}, clocks=clocks)
        # Detection only in P1, power states limited to P0/P1.
        self.assertTrue(all(power == 0b10 for power, detect in samples if detect))
        self.assertEqual({power for power, _ in samples}, {0b00, 0b10})
        self.assertEqual(samples[-1], (0b00, 0))
        # P1 before (at least the sys power_time, in rx cycles with margin) and after the detection.
        first = next(i for i, (_, detect) in enumerate(samples) if detect)
        self.assertGreaterEqual(sum(power == 0b10 for power, _ in samples[:first]), 50)
        return results

    def test_present_absent(self):
        for clocks in [{"sys": 100, "tx": (98, 21), "rx": (103, 47)},
                       {"sys": 100, "tx": (102, 0), "rx": (97, 5)}]:
            with self.subTest(clocks=clocks):
                results = self.simulate([True, False, False, True, True], clocks=clocks)
                self.assertEqual([r[:2] for r in results], [(1, 0), (0, 0), (0, 0), (1, 0), (1, 0)])

    def test_no_answer(self):
        # Reported, never taken for a receiver, and no effect on the next detection.
        results = self.simulate([True, None, True, False])
        self.assertEqual([r[:2] for r in results], [(1, 0), (0, 1), (1, 0), (0, 0)])

    def test_rx_reinit_before_detection(self):
        # RX re-initialization still in progress at the request: P1 time counted after it.
        results = self.simulate([True], ready_drop=range(10, 200))
        self.assertEqual(results[0][:2], (1, 0))
        self.assertGreater(results[0][2], 200 + 60)

class TestGTHSelfTest(unittest.TestCase):
    def test_idle_and_detection(self):
        class Detector(Module):
            def __init__(self):
                self.request, self.done, self.present = Signal(), Signal(), Signal()
        dut = Module()
        dut.submodules.detector = detector = Detector()
        dut.submodules.control  = control  = GTHSelfTest(detector)
        def generator():
            for enable, tx_idle, elecidle, request in product([0, 1], repeat=4):
                yield control.enable.eq(enable)
                yield control.tx_idle.eq(tx_idle)
                yield control.rx_elecidle.eq(elecidle)
                yield control.request.eq(request)
                for answer in [0, 1]:
                    yield detector.done.eq(answer)
                    yield detector.present.eq(answer)
                    for _ in range(5):
                        yield
                    self.assertEqual((yield control.rx_idle), tx_idle if enable else elecidle)
                    self.assertEqual((yield detector.request), request and not enable)
                    self.assertEqual((yield control.done), request if enable else answer)
                    self.assertEqual((yield control.present), 1 if enable else answer)
        run_simulation(dut, generator())

class TestGTHUSB3SerDes(unittest.TestCase):
    def make_serdes(self, **kwargs):
        platform = XilinxUSPPlatform("xczu7ev-ffvc1156-2-e", io=[])
        return GTHUSB3SerDes(platform,
            sys_clk      = Signal(),
            sys_clk_freq = 125e6,
            refclk_pads  = _pads("p", "n"),
            refclk_freq  = 125e6,
            tx_pads      = _pads("p", "n"),
            rx_pads      = _pads("p", "n"),
            **kwargs)

    def test_lfps_ports(self):
        names = ["rxlfpstresetdet", "rxlfpsu2lpexitdet", "rxlfpsu3wakedet"]
        def outputs(ip):
            return {i.name: i.expr for i in ip.items if isinstance(i, Instance.Output)}

        # Off by default: the qualified IP does not have these ports.
        ip = _instance(self.make_serdes().get_fragment(), "gth_usb3_hard8b10b")
        self.assertFalse([i.name for i in ip.items if "lfps" in getattr(i, "name", "")])

        serdes   = self.make_serdes(with_lfps_ports=True)
        fragment = serdes.get_fragment()
        ip       = _instance(fragment, "gth_usb3_hard8b10b")
        for name in ["txlfpstreset", "txlfpsu2lpexit", "txlfpsu3wake"]:
            self.assertEqual(_input(ip, f"{name}_in").value, 0)
        # Each detector sets its own flag asynchronously, then crosses to sys.
        for i, name in enumerate(names):
            det  = outputs(ip)[f"{name}_out"]
            flag, = [s for s in fragment.specials
                if isinstance(s, AsyncResetSynchronizer) and s.async_reset is det]
            self.assertIs(flag.cd, getattr(serdes.gth, f"cd_rx_lfps_det{i}"))
            self.assertEqual(len([s for s in fragment.specials
                if isinstance(s, MultiReg) and s.i is flag.cd.rst]), 1)

    def test_rx_detect_ports(self):
        # Off by default: P0, no detection, status outputs not connected.
        serdes = self.make_serdes()
        ip     = _instance(serdes.get_fragment(), "gth_usb3_hard8b10b")
        self.assertFalse(serdes.rx_detect_capable)
        self.assertEqual(_input(ip, "txpd_in").value, 0b00)
        self.assertEqual(_input(ip, "txdetectrx_in").value, 0)
        names = [getattr(i, "name", "") for i in ip.items]
        self.assertNotIn("phystatus_out", names)

        serdes   = self.make_serdes(with_rx_detect=True)
        fragment = serdes.get_fragment()
        ip       = _instance(fragment, "gth_usb3_hard8b10b")
        detector = serdes.gth.rx_detector
        outputs  = {i.name: i.expr for i in ip.items if isinstance(i, Instance.Output)}
        self.assertTrue(serdes.rx_detect_capable)
        self.assertIs(_input(ip, "txpd_in"), detector.txpd)
        self.assertIs(_input(ip, "txdetectrx_in"), detector.txdetectrx)
        self.assertEqual(_input(ip, "rxpd_in").value, 0b00) # RX clock kept for PHYSTATUS.
        self.assertIs(outputs["phystatus_out"], detector.phystatus)
        self.assertIs(outputs["rxstatus_out"],  detector.rxstatus)

    def test_self_test(self):
        # Off by default. With it, the idle filter and the detection go through its control.
        self.assertFalse(hasattr(self.make_serdes(with_rx_detect=True), "self_test"))
        serdes   = self.make_serdes(with_rx_detect=True, with_self_test=True)
        fragment = serdes.get_fragment()
        control  = serdes.self_test_control
        self.assertIs(serdes.self_test, control.enable)
        sources = [s.i for s in fragment.specials if isinstance(s, MultiReg)]
        self.assertTrue(any(i is control.rx_elecidle for i in sources))
        self.assertTrue(any(i is control.rx_idle for i in sources))
        self.assertFalse(any(i is serdes.gth.rx_idle for i in sources))

    def test_line_detector(self):
        # Off by default. With it: hard decoder off, raw words to the detector and to the fabric
        # decoders, LFPS and data as end of rx_idle.
        self.assertFalse(hasattr(self.make_serdes().gth, "line_detector"))
        serdes   = self.make_serdes(with_rx_detect=True, with_self_test=True, with_line_detector=True)
        fragment = serdes.get_fragment()
        ip       = _instance(fragment, "gth_usb3_hard8b10b")
        gth      = serdes.gth
        self.assertEqual(_input(ip, "rx8b10ben_in").value, 0)
        sources = [s.i for s in fragment.specials if isinstance(s, MultiReg)]
        self.assertTrue(any(i is gth.line_control.idle for i in sources))
        self.assertIs(_input(ip, "rxpmareset_in"), gth.line_control.pma_reset)
        self.assertFalse(any(i is gth.rx_idle for i in sources))
        self.assertIsNotNone(serdes.rx_substitution.checker)

    def test_resets_from_registers(self):
        # Asynchronous in the IP: a glitch of combinatorial logic would reset the transceiver.
        dut = GTH4Hard8b10b(Signal(), 125e6, Signal(), _pads("p", "n"), _pads("p", "n"))
        dut.clock_domains.cd_sys = ClockDomain("sys")
        fragment  = dut.get_fragment()
        ip        = _instance(fragment, "gth_usb3_hard8b10b")
        registers = list_targets(fragment.sync["sys"])
        for name in ["gtwiz_reset_all_in", "gtwiz_reset_rx_datapath_in"]:
            self.assertIn(_input(ip, name), registers)

    def test_line_detector_align(self):
        # The clock recovery is only released for data that the LTSSM expects (rx_align).
        dut = GTH4Hard8b10b(Signal(), 125e6, Signal(), _pads("p", "n"), _pads("p", "n"),
            with_line_detector=True)
        dut.clock_domains.cd_sys = ClockDomain("sys")
        fragment = dut.get_fragment()
        ip       = _instance(fragment, "gth_usb3_hard8b10b")
        fragment.specials.remove(ip)
        outputs  = {i.name: i.expr for i in ip.items if isinstance(i, Instance.Output)}
        hold     = _input(ip, "rxcdrhold_in")
        holds    = {0: [], 1: []}
        def drive():
            for name in ["gtwiz_userclk_rx_active_out", "gtwiz_reset_rx_done_out"]:
                yield outputs[name].eq(1)
            for align in [0, 1]:
                yield dut.rx_align.eq(align)
                for _ in range(1500):
                    yield
                    holds[align].append((yield hold))
        uid    = dut.tx_control.events.duid
        clocks = {name: 100 for name in ["sys", "rx", "rx_status", "tx", "tx_status", f"from{uid}",
            f"to{uid}"]}
        run_simulation(fragment, {"sys": drive()}, clocks=clocks)
        self.assertTrue(all(holds[0]))
        self.assertFalse(all(holds[1]))

    def test_line_detector_words(self):
        # Words of the IP to the outputs: symbols decoded in the fabric, idle, clock recovery hold and
        # receiver reset.
        dut = GTH4Hard8b10b(Signal(), 125e6, Signal(), _pads("p", "n"), _pads("p", "n"),
            with_line_detector=True)
        dut.clock_domains.cd_sys = ClockDomain("sys")
        fragment = dut.get_fragment()
        ip       = _instance(fragment, "gth_usb3_hard8b10b")
        fragment.specials.remove(ip)
        outputs  = {i.name: i.expr for i in ip.items if isinstance(i, Instance.Output)}
        hold     = _input(ip, "rxcdrhold_in")
        reset    = _input(ip, "rxpmareset_in")

        prng = random.Random(1)
        symbols, words, rd = [], [], 0
        for n in range(800):
            word = 0
            for lane in range(4):
                k        = int(n % 16 == 0)
                byte     = K(28, 5) if k else prng.randrange(256)
                code, rd = encode_8b10b(byte, k, rd)
                code     = sum(((code >> (9 - i)) & 1) << i for i in range(10)) # a first.
                word    |= code << (10*lane)
                symbols.append((byte, k))
            words.append(word)

        received, holds, idles, resets = [], [], [], []
        def drive():
            for name in ["gtwiz_userclk_rx_active_out", "gtwiz_reset_rx_done_out"]:
                yield outputs[name].eq(1)
            for word in [0]*20 + words + [0]*40:
                for name, shift, width in [("gtwiz_userdata_rx_out", 0, 8), ("rxctrl0_out", 8, 1),
                    ("rxctrl1_out", 9, 1)]:
                    yield outputs[name].eq(sum(
                        ((word >> (10*i + shift)) & (2**width - 1)) << (width*i) for i in range(4)))
                yield
                data, ctrl = (yield dut.source.data), (yield dut.source.ctrl)
                received.extend(((data >> 8*i) & 0xff, (ctrl >> i) & 1) for i in range(4))
                holds.append((yield hold))
                idles.append((yield dut.line_control.idle))
                resets.append((yield reset))

        uid    = dut.tx_control.events.duid
        clocks = {name: 100 for name in ["sys", "rx", "rx_status", "tx", "tx_status", f"from{uid}",
            f"to{uid}"]}
        run_simulation(fragment, {"rx": drive()}, clocks=clocks)
        start = next(i for i in range(len(received)) if received[i:i+8] == symbols[:8])
        self.assertEqual(received[start:start+len(symbols)], symbols)
        for flags in [holds, idles]:
            self.assertEqual(flags[:512],    [1]*512) # Settle time after the receiver reset.
            self.assertEqual(flags[550:820], [0]*270)
            self.assertEqual(flags[-5:],     [1]*5)
        self.assertFalse(any(resets[:820]))
        self.assertTrue(resets[-1])

    def test_raw_rx(self):
        serdes   = self.make_serdes(with_raw_rx=True)
        fragment = serdes.get_fragment()
        ip       = _instance(fragment, "gth_usb3_hard8b10b")
        # Decoder on by default, its enable synchronized to the RX clock.
        self.assertEqual(_input(ip, "rx8b10ben_in").reset.value, 1)
        crossing, = [s for s in fragment.specials
            if isinstance(s, MultiReg) and s.i is serdes.gth.rx_raw]
        self.assertEqual(crossing.odomain, "rx")
        self.assertIs(crossing.o, serdes.gth.rx_raw_active)
        self.assertEqual(len(serdes.gth.rx_raw_data), 40)

        # Bring-up: the CP0 checker enable from the same synchronizer.
        serdes   = self.make_serdes(with_raw_rx=True)
        bringup  = GTHBringup(serdes, 125e6)
        fragment = bringup.get_fragment()
        self.assertFalse([s for s in fragment.specials
            if isinstance(s, MultiReg) and s.o is bringup.cp0_checker.enable])
        self.assertFalse([s for s in fragment.specials
            if isinstance(s, MultiReg) and s.odomain == "rx" and s.i is bringup._cp0_rx.storage])

    def test_elaboration_and_ip_connection(self):
        serdes = self.make_serdes()
        fragment = serdes.get_fragment()
        ip = _instance(fragment, "gth_usb3_hard8b10b")

        # Hard 8b/10b enabled, raw decode sidebands mapped to the USB3SerDes decoders.
        self.assertEqual(_input(ip, "rx8b10ben_in").value, 1)
        self.assertEqual(_input(ip, "tx8b10ben_in").value, 1)
        self.assertEqual(_input(ip, "rxelecidlemode_in").value, 0b00)
        self.assertEqual(_input(ip, "rxcommadeten_in").value, 1)
        self.assertEqual(_input(ip, "rxoobreset_in").value, 0)
        self.assertEqual(_input(ip, "rxslide_in").value, 0)
        self.assertEqual(_input(ip, "rxpd_in").value, 0b00)
        self.assertEqual(_input(ip, "txpd_in").value, 0b00)
        self.assertEqual(_input(ip, "txpdelecidlemode_in").value, 0) # In step with the words.
        self.assertEqual(_input(ip, "txdiffctrl_in").value, 0b11000)
        self.assertEqual(_input(ip, "txdetectrx_in").value, 0)
        self.assertIs(_input(ip, "txelecidle_in"), serdes.gth.tx_control.idle_tx)
        for port, source, domain in [
            ("txinhibit_in",     serdes.gth.tx_inhibit,  "tx"),
            ("txpolarity_in",    serdes.gth.tx_polarity, "tx"),
            ("rxpolarity_in",    serdes.gth.rx_polarity, "rx"),
            ("rxmcommaalignen_in", serdes.gth.rx_align, "rx"),
            ("rxpcommaalignen_in", serdes.gth.rx_align, "rx"),
        ]:
            with self.subTest(port=port):
                dst = _input(ip, port)
                crossing, = [s for s in fragment.specials if isinstance(s, MultiReg) and s.o is dst]
                self.assertEqual(crossing.odomain, domain)
                self.assertGreaterEqual(crossing.n, 2)
                if port in ("txinhibit_in", "rxmcommaalignen_in", "rxpcommaalignen_in"):
                    self.assertTrue(any(getattr(s, "l", None) is crossing.i and s.r is source
                        for s in fragment.sync["sys"]))
                else:
                    self.assertIs(crossing.i, source)
        self.assertIsInstance(_input(ip, "rxcdrhold_in"), Signal)
        self.assertIsInstance(_input(ip, "gtrefclk0_in"), Signal)

        # Hard decoder status is predecoded: no fabric RX8b10bChecker.
        self.assertIsNone(serdes.rx_substitution.checker)
        self.assertEqual(serdes.xcvr_name, "gth")
        self.assertEqual(len(serdes.gth.decoders), 4)
        self.assertEqual(len(serdes.gth.tx_pattern), 40)
        self.assertEqual(serdes.gth.tx_clk_freq, 125e6)
        self.assertEqual(serdes.gth.rx_clk_freq, 125e6)
        self.assertEqual(len(serdes.gth.sink.data), 32)
        self.assertEqual(len(serdes.gth.source.data), 32)

    def test_wrong_clocking_rejected(self):
        platform = XilinxUSPPlatform("xczu7ev-ffvc1156-2-e", io=[])
        with self.assertRaises(AssertionError):
            GTHUSB3SerDes(platform,
                sys_clk      = Signal(),
                sys_clk_freq = 100e6,
                refclk_pads  = _pads("p", "n"),
                refclk_freq  = 125e6,
                tx_pads      = _pads("p", "n"),
                rx_pads      = _pads("p", "n"))

    def test_phy_and_debug_elaboration(self):
        # Debug expects gt.drp_mux/drp/decoders; PHY expects the standard SerDes interface.
        class Top(LiteXModule):
            def __init__(self):
                platform = XilinxUSPPlatform("xczu7ev-ffvc1156-2-e", io=[])
                self.cd_sys = ClockDomain()
                self.sys_clk = Signal()
                self.comb += self.cd_sys.clk.eq(self.sys_clk)
                self.submodules.serdes = GTHUSB3SerDes(platform,
                    sys_clk      = self.sys_clk,
                    sys_clk_freq = 125e6,
                    refclk_pads  = _pads("p", "n"),
                    refclk_freq  = 125e6,
                    tx_pads      = _pads("p", "n"),
                    rx_pads      = _pads("p", "n"))
                self.submodules.phy = USB3PHY(self.serdes, sys_clk_freq=125e6, role="device")
                self.submodules.phy_debug = USB3PHYDebug(self.phy, self.serdes, 125e6)
                self.submodules.serdes_debug = USB3SerDesDebug(self.serdes, 125e6,
                    ltssm_state=self.phy.ltssm_state)
        top = Top()
        fragment = top.get_fragment()
        _instance(fragment, "gth_usb3_hard8b10b")

    def test_bringup_elaboration(self):
        class BringupTop(LiteXModule):
            def __init__(self):
                platform = XilinxUSPPlatform("xczu7ev-ffvc1156-2-e", io=[])
                self.cd_sys = ClockDomain()
                self.sys_clk = Signal()
                self.comb += self.cd_sys.clk.eq(self.sys_clk)
                self.submodules.serdes = GTHUSB3SerDes(platform,
                    sys_clk      = self.sys_clk,
                    sys_clk_freq = 125e6,
                    refclk_pads  = _pads("p", "n"),
                    refclk_freq  = 125e6,
                    tx_pads      = _pads("p", "n"),
                    rx_pads      = _pads("p", "n"))
                self.submodules.bringup = GTHBringup(self.serdes, 125e6)
                self.submodules.debug = USB3SerDesDebug(self.serdes, 125e6)
        top = BringupTop()
        fragment = top.get_fragment()
        _instance(fragment, "gth_usb3_hard8b10b")
        self.assertIsInstance(top.serdes.gth.rx_bufstatus, Signal)
        self.assertIsInstance(top.serdes.gth.rx_cdrhold, Signal)

# Predecoded RX error substitution -----------------------------------------------------------------

class _HardDecoder:
    predecoded = True

    def __init__(self):
        self.invalid         = Signal()
        self.disparity_error = Signal()

class _HardSerDes:
    def __init__(self):
        self.decoders = [_HardDecoder() for _ in range(4)]

class _SubDUT(LiteXModule):
    def __init__(self, with_disparity=True):
        self.serdes = _HardSerDes()
        self.submodules.substitution = RXErrorSubstitution(self.serdes, "sys",
            with_disparity=with_disparity)

class TestPredecodedErrorSubstitution(unittest.TestCase):
    def check(self, with_disparity, expected_ctrl, expected_data):
        dut = _SubDUT(with_disparity=with_disparity)
        self.assertIsNone(dut.substitution.checker)

        def generator():
            yield dut.substitution.sink.valid.eq(1)
            yield dut.substitution.source.ready.eq(1)
            yield dut.substitution.sink.data.eq(0x33221100)
            yield dut.substitution.sink.ctrl.eq(0)
            yield dut.serdes.decoders[1].invalid.eq(1)
            yield dut.serdes.decoders[3].disparity_error.eq(1)
            yield
            self.assertEqual((yield dut.substitution.source.ctrl), expected_ctrl)
            self.assertEqual((yield dut.substitution.source.data), expected_data)

        run_simulation(dut, [generator()])

    def test_invalid_and_disparity_substituted(self):
        self.check(True, 0b1010, 0x9c229c00)

    def test_disparity_ignored_when_disabled(self):
        self.check(False, 0b0010, 0x33229c00)

if __name__ == "__main__":
    unittest.main()
