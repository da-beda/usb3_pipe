#
# This file is part of USB3-PIPE project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import unittest

from migen import *
from migen.fhdl.specials import Instance

from litex.build.xilinx import XilinxUSPPlatform
from litex.gen import LiteXModule
from litex.gen.sim import run_simulation
from litex.soc.interconnect import stream

from usb3_pipe.common   import K
from usb3_pipe.datapath import RXErrorSubstitution
from usb3_pipe        import GTHUSB3SerDes, USB3PHY
from usb3_pipe.debug  import USB3PHYDebug, USB3SerDesDebug
from usb3_pipe.gth_bringup import GTHBringup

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

class TestGTHUSB3SerDes(unittest.TestCase):
    def make_serdes(self):
        platform = XilinxUSPPlatform("xczu7ev-ffvc1156-2-e", io=[])
        return GTHUSB3SerDes(platform,
            sys_clk      = Signal(),
            sys_clk_freq = 125e6,
            refclk_pads  = _pads("p", "n"),
            refclk_freq  = 125e6,
            tx_pads      = _pads("p", "n"),
            rx_pads      = _pads("p", "n"))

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
        self.assertEqual(_input(ip, "txpdelecidlemode_in").value, 1)
        self.assertEqual(_input(ip, "txdiffctrl_in").value, 0b11000)
        self.assertEqual(_input(ip, "txdetectrx_in").value, 0)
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
