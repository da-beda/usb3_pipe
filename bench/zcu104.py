#!/usr/bin/env python3

#
# This file is part of USB3-PIPE project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""USB3-PIPE on the Xilinx ZCU104 board (UltraScale+ GTH, Option A2 hard 8b/10b).

FMC LPC J5 DP0 -> USB3 adapter (FMC LPC DP0 lane 3 / GTHE4_CHANNEL_X0Y15, bank 226).
Reference clock: 125MHz low-jitter oscillator on FMC GBTCLK0_M2C (V8/V7 = MGTREFCLK0_226).
User clocks/sys: 125MHz from the ZCU104 onboard clk125 oscillator.

Prerequisite: generate the GT Wizard hard-8b10b IP with
  vivado -mode batch -nojournal -nolog -source tools/vivado/gth_usb3_hard8b10b.tcl

Build and load (JTAG, volatile): ./bench/zcu104.py --build --load [--example <name>].
Shared options: bench/usb3_soc.py.
"""

import argparse
import os

import common # Repository root on the path.

from migen import *

from litex.gen import *

from litex.build.generic_platform import *
from litex.build.xilinx import XilinxUSPPlatform, VivadoProgrammer

from usb3_pipe import GTHUSB3SerDes

from usb3_soc import USB3BaseSoC, add_usb3_device, usb3_analyzer
from usb3_soc import usb3_soc_args, usb3_soc_argdict, usb3_soc_build

# Platform -----------------------------------------------------------------------------------------

# ZCU104 clock/LEDs + FMC LPC J5 DP0 pins (bank 226 lane 3, provisional board-revision mapping).
_io = [
    ("clk125", 0,
        Subsignal("p", Pins("F23")),
        Subsignal("n", Pins("E23")),
        IOStandard("LVDS"),
    ),
    ("user_led", 0, Pins("D5"), IOStandard("LVCMOS33")),
    ("user_led", 1, Pins("D6"), IOStandard("LVCMOS33")),
    ("user_led", 2, Pins("A5"), IOStandard("LVCMOS33")),
    ("user_led", 3, Pins("B5"), IOStandard("LVCMOS33")),
    # FMC LPC DP0 (GTH lane 3, bank 226): MGTREFCLK0_226 and TX/RX pair.
    ("gth_refclk", 0,
        Subsignal("p", Pins("V8")),
        Subsignal("n", Pins("V7")),
    ),
    ("usb3_tx", 0,
        Subsignal("p", Pins("N6")),
        Subsignal("n", Pins("N5")),
    ),
    ("usb3_rx", 0,
        Subsignal("p", Pins("P4")),
        Subsignal("n", Pins("P3")),
    ),
]

class Platform(XilinxUSPPlatform):
    default_clk_name   = "clk125"
    default_clk_period = 1e9/125e6

    def __init__(self, toolchain="vivado"):
        XilinxUSPPlatform.__init__(self, "xczu7ev-ffvc1156-2-e", _io, toolchain=toolchain)

    def create_programmer(self):
        return VivadoProgrammer()

    def do_finalize(self, fragment):
        XilinxUSPPlatform.do_finalize(self, fragment)
        self.add_period_constraint(self.lookup_request("clk125", loose=True), 1e9/125e6)
        self.add_period_constraint(self.lookup_request("gth_refclk", loose=True), 1e9/125e6)

# CRG ----------------------------------------------------------------------------------------------

class _CRG(LiteXModule):
    def __init__(self, platform, sys_clk_freq):
        self.cd_sys = ClockDomain()

        # # #

        clk125 = platform.request("clk125")
        clk125_ibuf = Signal()
        self.specials += [
            Instance("IBUFDS", i_I=clk125.p, i_IB=clk125.n, o_O=clk125_ibuf),
            Instance("BUFG",   i_I=clk125_ibuf, o_O=self.cd_sys.clk),
        ]

# USB3SoC ------------------------------------------------------------------------------------------

def default_gth_ip_xci():
    root = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))
    return os.path.join(root, "build", "vivado", "gth_usb3_hard8b10b_project",
        "gth_usb3_hard8b10b.srcs", "sources_1", "ip", "gth_usb3_hard8b10b",
        "gth_usb3_hard8b10b.xci")

class USB3SoC(USB3BaseSoC):
    def __init__(self, platform, xci=None,
        with_analyzer=False, analyzer_group="link", analyzer_csv="analyzer.csv",
        usb3_kwargs={}, **kwargs):
        sys_clk_freq = int(125e6)

        if xci is None:
            xci = default_gth_ip_xci()
        if not os.path.exists(xci):
            raise FileNotFoundError(
                f"GT Wizard IP not found: {xci}\n"
                "Generate it with tools/vivado/gth_usb3_hard8b10b.tcl first.")
        platform.add_ip(xci)

        # CRG --------------------------------------------------------------------------------------
        self.crg = _CRG(platform, sys_clk_freq)

        # USB3BaseSoC ------------------------------------------------------------------------------
        USB3BaseSoC.__init__(self, platform, sys_clk_freq, **kwargs)

        # USB3 SerDes ------------------------------------------------------------------------------
        usb3_serdes = GTHUSB3SerDes(platform,
            sys_clk      = self.crg.cd_sys.clk,
            sys_clk_freq = sys_clk_freq,
            refclk_pads  = platform.request("gth_refclk"),
            refclk_freq  = 125e6,
            tx_pads      = platform.request("usb3_tx"),
            rx_pads      = platform.request("usb3_rx"))

        # USB3 (PHY, Debug, Core, Leds) ------------------------------------------------------------
        add_usb3_device(self, usb3_serdes,
            leds = [platform.request("user_led", i) for i in range(3)],
            **usb3_kwargs)

        # Analyzer ---------------------------------------------------------------------------------
        if with_analyzer:
            self.analyzer = usb3_analyzer(self, analyzer_group, analyzer_csv)

# Build --------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description="USB3-PIPE on the Xilinx ZCU104 board (UltraScale+ GTH hard 8b/10b).")
    parser.add_argument("--xci", default=None, help="Generated GT Wizard hard-8b10b IP XCI path.")
    # No UART: JTAGBone.
    usb3_soc_args(parser, output_dir="build/zcu104", with_uartbone=False)
    args = parser.parse_args()

    platform = Platform()
    soc = USB3SoC(platform,
        xci  = args.xci,
        **usb3_soc_argdict(args))
    usb3_soc_build(parser, args, soc)

if __name__ == "__main__":
    main()
