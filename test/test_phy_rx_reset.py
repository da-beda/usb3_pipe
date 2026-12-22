#
# This file is part of USB3-PIPE project.
#
# Copyright (c) 2019-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import unittest

from migen import *

from litex.gen import *

from usb3_pipe.phy import USB3PHY

from test.model.gt import GTModel

# SerDes RX Re-initialization ----------------------------------------------------------------------

class TestPHYRXReset(unittest.TestCase):
    def test_rx_reset_on_exit_to_rx_detect(self):
        # No partner: Polling.LFPS times out and the (Downstream) port exits to Rx.Detect, where the
        # SerDes RX is re-initialized (and only there).
        gt  = GTModel(tx_ready=False)
        dut = USB3PHY(serdes=gt, sys_clk_freq=int(125e6), role="host", with_endianness_swap=False,
            timer_scale=100000)
        dut.submodules += gt
        exit_to_rx_detect = dut.ltssm_states["Polling.ExitToRxDetect"]

        def generator(dut):
            dut.samples = []
            for _ in range(4000):
                dut.samples.append(((yield dut.ltssm_state), (yield gt.rx_reset)))
                yield

        run_simulation(dut, generator(dut))
        resets = [state for state, rx_reset in dut.samples if rx_reset]
        self.assertGreater(len(resets), 0)
        self.assertEqual(set(resets), {exit_to_rx_detect})
        self.assertTrue(all(rx_reset for state, rx_reset in dut.samples
            if state == exit_to_rx_detect))

# Receiver Detection -------------------------------------------------------------------------------

class TestPHYRXDetect(unittest.TestCase):
    def test_no_lfps_before_receiver(self):
        # Nothing is transmitted until the SerDes detects a receiver, then Polling.LFPS starts.
        for role in ["device", "host"]:
            with self.subTest(role=role):
                gt  = GTModel(tx_ready=False, rx_detect_cycles=20)
                dut = USB3PHY(serdes=gt, sys_clk_freq=int(125e6), role=role,
                    with_endianness_swap=False, timer_scale=10000, with_rx_detect=True)
                dut.submodules += gt
                polling = dut.ltssm_states["Polling.LFPS"]

                def generator(dut):
                    detections, bursts = 0, 0
                    yield gt.rx_idle.eq(1) # No LFPS received (Warm Reset).
                    yield
                    for _ in range(600):
                        detections += (yield gt.rx_detect_done)
                        self.assertEqual((yield gt.tx_idle), 1)
                        self.assertEqual((yield gt.tx_lfps), 0)
                        self.assertNotEqual((yield dut.ltssm_state), polling)
                        yield
                    self.assertGreaterEqual(detections, 3)
                    yield gt.rx_present.eq(1)
                    for _ in range(1200):
                        bursts += (yield gt.tx_lfps)
                        if bursts:
                            self.assertEqual((yield gt.rx_detect), 0)
                        yield
                    self.assertGreater(bursts, 0)
                    self.assertEqual((yield dut.ltssm_state), polling)

                run_simulation(dut, generator(dut))

    def test_serdes_without_detection(self):
        with self.assertRaises(AssertionError):
            USB3PHY(serdes=GTModel(), sys_clk_freq=int(125e6), with_rx_detect=True)

if __name__ == "__main__":
    unittest.main()
