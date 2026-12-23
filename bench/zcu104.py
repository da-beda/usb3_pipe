#!/usr/bin/env python3

#
# This file is part of USB3-PIPE project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""USB3-PIPE on the Xilinx ZCU104 board (UltraScale+ GTH, Option A2 hard 8b/10b).

FMC LPC J5 DP0 -> USB3 adapter (FMC LPC DP0 lane 3 / GTHE4_CHANNEL_X0Y15, bank 226).
Reference clock: 125MHz low-jitter oscillator on FMC GBTCLK0_M2C (V8/V7 = MGTREFCLK0_226),
or with --onboard-refclk the ZCU104 onboard 156.25MHz HDMI_DRU_CLOCK on MGTREFCLK1_226
(U10/U9), requiring the 156.25MHz IP variant (--generate-ip --onboard-refclk).
User clocks/sys: 125MHz from the ZCU104 onboard clk125 oscillator.
PL UART (FT4232H) pins C19/A20: UARTBone by default; --with-jtagbone adds JTAGBone.

Prerequisite: generate the GT Wizard hard-8b10b IP with
  vivado -mode batch -nojournal -nolog -source tools/vivado/gth_usb3_hard8b10b.tcl
(or add --generate-ip to this target when Vivado is on PATH).

Build and load (volatile): ./bench/zcu104.py --build --load [--example <name>].
Bring-up (SerDes-only, no PHY/LTSSM/Core, with GTH debug CSRs):
  ./bench/zcu104.py --bringup --onboard-refclk --build --load [--with-analyzer]
  ./bench/gth_bringup.py --csr-csv build/zcu104_bringup_onboard/csr.csv status
Shared options: bench/usb3_soc.py.
"""

import argparse
import os
import subprocess

import common # Repository root on the path.

from migen import *

from litex.gen import *

from litex.build.generic_platform import *
from litex.build.xilinx import XilinxUSPPlatform, VivadoProgrammer

from usb3_pipe import GTHUSB3SerDes
from usb3_pipe.debug import USB3SerDesDebug
from usb3_pipe.gth_bringup import GTHBringup, gth_bringup_analyzer_signals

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
    # PL UART (FT4232H serial port; C19/A20).
    ("serial", 0,
        Subsignal("tx", Pins("C19")),
        Subsignal("rx", Pins("A20")),
        IOStandard("LVCMOS18"),
    ),
]

class Platform(XilinxUSPPlatform):
    default_clk_name   = "clk125"
    default_clk_period = 1e9/125e6

    def __init__(self, toolchain="vivado", onboard_refclk=False):
        self.onboard_refclk = onboard_refclk
        io = list(_io)
        if onboard_refclk:
            # ZCU104 onboard IDT8T49N287 Q0 HDMI_DRU_CLOCK 156.25MHz (MGTREFCLK1_226).
            io = [
                ("gth_refclk", 0,
                    Subsignal("p", Pins("U10")),
                    Subsignal("n", Pins("U9")),
                ) if r[0] == "gth_refclk" else r
                for r in io
            ]
        XilinxUSPPlatform.__init__(self, "xczu7ev-ffvc1156-2-e", io, toolchain=toolchain)

    def create_programmer(self):
        return VivadoProgrammer()

    def do_finalize(self, fragment):
        XilinxUSPPlatform.do_finalize(self, fragment)
        self.add_period_constraint(self.lookup_request("clk125", loose=True), 1e9/125e6)
        refclk_period = 1e9/156.25e6 if self.onboard_refclk else 1e9/125e6
        self.add_period_constraint(self.lookup_request("gth_refclk", loose=True), refclk_period)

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

def gth_ip_project(onboard_refclk=False, lfps_ports=False):
    return "gth_usb3_hard8b10b{}{}_project".format(
        "_156m25" if onboard_refclk else "",
        "_lfps"   if lfps_ports     else "")

def default_gth_ip_xci(onboard_refclk=False, lfps_ports=False):
    root = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))
    return os.path.join(root, "build", "vivado", gth_ip_project(onboard_refclk, lfps_ports),
        "gth_usb3_hard8b10b.srcs", "sources_1", "ip", "gth_usb3_hard8b10b",
        "gth_usb3_hard8b10b.xci")

class USB3SoC(USB3BaseSoC):
    def __init__(self, platform, xci=None, bringup=False, lfps_ports=False, cp0=False,
        rx_detect=False, self_test=False, line_detector=False, with_analyzer=False,
        analyzer_group="link", analyzer_csv="analyzer.csv", usb3_kwargs={}, **kwargs):
        sys_clk_freq = int(125e6)
        onboard_refclk = getattr(platform, "onboard_refclk", False)
        refclk_freq = 156.25e6 if onboard_refclk else 125e6

        if xci is None:
            xci = default_gth_ip_xci(onboard_refclk, lfps_ports)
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
            sys_clk            = self.crg.cd_sys.clk,
            sys_clk_freq       = sys_clk_freq,
            refclk_pads        = platform.request("gth_refclk"),
            refclk_freq        = refclk_freq,
            tx_pads            = platform.request("usb3_tx"),
            rx_pads            = platform.request("usb3_rx"),
            with_lfps_ports    = lfps_ports,
            with_raw_rx        = cp0,
            with_rx_detect     = rx_detect,
            with_self_test     = self_test,
            with_line_detector = line_detector)
        self.usb3_serdes = usb3_serdes

        # Bring-up (SerDes-only) mode -------------------------------------------------------------
        if bringup:
            self.submodules.usb3_serdes_debug = USB3SerDesDebug(usb3_serdes, sys_clk_freq)
            self.submodules.usb3_gth_bringup  = GTHBringup(usb3_serdes, sys_clk_freq)
            leds = [platform.request("user_led", i) for i in range(3)]
            self.comb += [
                leds[0].eq(usb3_serdes.ready),
                leds[1].eq(usb3_serdes.rx_idle),
                leds[2].eq(usb3_serdes.rx_errors),
            ]
            if with_analyzer:
                from litescope import LiteScopeAnalyzer
                self.analyzer = LiteScopeAnalyzer(
                    gth_bringup_analyzer_signals(self.usb3_gth_bringup, usb3_serdes),
                    depth        = 4096,
                    clock_domain = "sys",
                    register     = True,
                    csr_csv      = analyzer_csv,
                )
            return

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
    parser.add_argument("--generate-ip", action="store_true",
        help="(Re)generate the GT Wizard hard-8b10b IP with Vivado before building.")
    parser.add_argument("--onboard-refclk", action="store_true",
        help="Use ZCU104 onboard 156.25MHz MGTREFCLK1_226 (U10/U9) instead of FMC GBTCLK0_M2C.")
    parser.add_argument("--bringup", action="store_true",
        help="SerDes-only bring-up mode (no USB3PHY/LTSSM/Core).")
    parser.add_argument("--lfps-ports", action="store_true",
        help="Expose the GTHE4 LFPS detectors (with --bringup, separate IP variant).")
    parser.add_argument("--cp0", action="store_true",
        help="Compliance pattern CP0 checker/generator (with --bringup).")
    parser.add_argument("--rx-detect", action="store_true",
        help="GTH receiver detection: Rx.Detect before the training, on request with --bringup.")
    parser.add_argument("--self-test", action="store_true",
        help="Link training without a partner on request (with --with-serdes-debug, "
             "bench/gth_self_test.py).")
    parser.add_argument("--line-detector", action="store_true",
        help="LFPS and data found in the raw received words instead of the GTH idle detector.")
    usb3_soc_args(parser, output_dir="build/zcu104", with_uartbone=True)
    args = parser.parse_args()
    if (args.lfps_ports or args.cp0) and not args.bringup:
        parser.error("--lfps-ports/--cp0 require --bringup.")
    if args.self_test and (args.bringup or not args.with_serdes_debug):
        parser.error("--self-test requires --with-serdes-debug, without --bringup.")
    if args.bringup and args.output_dir == "build/zcu104":
        args.output_dir = ("build/zcu104_bringup_onboard" if args.onboard_refclk
            else "build/zcu104_bringup")

    if args.generate_ip:
        root = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))
        env = os.environ.copy()
        env["GTH_PROJECT_NAME"] = gth_ip_project(args.onboard_refclk, args.lfps_ports)
        if args.onboard_refclk:
            env["GTH_REFCLK_FREQ"] = "156.25"
        if args.lfps_ports:
            env["GTH_LFPS_PORTS"] = "1"
        subprocess.check_call(["vivado", "-mode", "batch", "-nojournal", "-nolog",
            "-source", os.path.join(root, "tools", "vivado", "gth_usb3_hard8b10b.tcl")],
            cwd=root, env=env)

    platform = Platform(onboard_refclk=args.onboard_refclk)
    argdict = usb3_soc_argdict(args)
    if args.bringup:
        soc = USB3SoC(platform,
            xci           = args.xci,
            bringup       = True,
            lfps_ports    = args.lfps_ports,
            cp0           = args.cp0,
            rx_detect     = args.rx_detect,
            line_detector = args.line_detector,
            with_analyzer = args.with_analyzer,
            analyzer_csv  = os.path.join(args.output_dir, "analyzer.csv"),
            with_uartbone = argdict["with_uartbone"],
            with_jtagbone = argdict["with_jtagbone"],
        )
    else:
        soc = USB3SoC(platform,
            xci           = args.xci,
            rx_detect     = args.rx_detect,
            self_test     = args.self_test,
            line_detector = args.line_detector,
            **argdict)
    usb3_soc_build(parser, args, soc)

if __name__ == "__main__":
    main()
