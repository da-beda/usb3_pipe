#!/usr/bin/env python3

#
# This file is part of USB3-PIPE project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Link training without a partner on the UltraScale+ GTH (GTHUSB3SerDes with_self_test, through
litex_server): the data is looped in the transceiver (near-end PMA), the LFPS in the fabric.

Build (PHY only, without the Device Core: the link never leaves U0 by itself):
  ./bench/zcu104.py --onboard-refclk --rx-detect --with-serdes-debug --self-test --no-core --build
Run (JSON lines, exit code 1 on a failed check):
  ./bench/gth_self_test.py --csr-csv build/zcu104/csr.csv train --count 100
  ./bench/gth_self_test.py --csr-csv build/zcu104/csr.csv hold --seconds 600
  ./bench/gth_self_test.py --csr-csv build/zcu104/csr.csv recover --count 100
  ./bench/gth_self_test.py --csr-csv build/zcu104/csr.csv rx-reset --count 20
  ./bench/gth_self_test.py --csr-csv build/zcu104/csr.csv open --seconds 10 (Without partner: no training.)

- train  : link trainings from the PHY reset to U0, with the states and their times.
- hold   : U0 without Recovery nor receive error.
- recover: Recovery on request (there is no Link Layer to ask for it) and back to U0.
- rx-reset: receiver reset in U0. No COM aligns the receiver again there, so its errors are taken for
  a Warm Reset after 25ms, and the link must train again without help.
- open   : self test off, nothing connected: the PHY must stay in Rx.Detect.
"""

import sys
import json
import time
import argparse

from common     import add_remote_args, open_remote # First: repository root on the path.
from usb3_debug import USB3DebugClient

NEAR_END_PMA = 0b010

# States of a training without a partner, in this order (Rx.Detect with --rx-detect only).
TRAINING_STATES = ["Polling.LFPS", "Polling.RxEQ", "Polling.Active", "Polling.Configuration",
    "Polling.Idle", "U0"]
RECOVERY_STATES = ["Recovery.Active", "Recovery.Configuration", "Recovery.Idle", "U0"]

# Self Test Client ---------------------------------------------------------------------------------

class SelfTest:
    def __init__(self, bus):
        self.bus   = bus
        self.debug = USB3DebugClient(bus)
        if not hasattr(bus.regs, "usb3_serdes_debug_self_test"):
            raise SystemExit("No self test in this bitstream (bench/zcu104.py --self-test).")

    def configure(self, enable):
        """Set the self test and the loopback, both only with the PHY in reset."""
        self.debug.reg("phy_reset").write(1)
        self.bus.regs.usb3_serdes_debug_self_test.write(int(enable))
        self.bus.regs.usb3_serdes_debug_loopback.write(NEAR_END_PMA if enable else 0)
        self.debug.rx_reset()
        self.debug.reg("phy_reset").write(0)

    def state(self):
        return self.debug.state_name(self.debug.reg("status").read() & 0xff)

    def wait_u0(self, timeout=2.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.state() == "U0":
                return True
        return False

    def train(self, index):
        self.debug.history_freeze()
        self.debug.retrain(reset_time=0.001)
        u0          = self.wait_u0()
        count, path = self.debug.history()
        self.debug.clear() # Errors before the lock of the receiver are expected, not after.
        time.sleep(0.02)
        status = self.debug.status()
        names  = [name for _, name in path]
        times  = {name: (t - path[0][0]) & 0xffffffff for t, name in path}
        return {
            "train"  : index,
            "ok"     : u0 and names[-len(TRAINING_STATES):] == TRAINING_STATES and
                status["ltssm_state"] == "U0" and status["transitions"] == 0 and
                self.errors(status) == 0,
            "states" : names,
            "us"     : [times[name] for name in names],
            "errors" : self.errors(status),
        }

    @staticmethod
    def errors(status):
        return status["rx_errors_cycles"] + status["rx_decoder_invalid"] + status["rx_disparity"]

    def hold(self, seconds, period=5.0):
        self.debug.clear()
        start = time.monotonic()
        while True:
            left   = seconds - (time.monotonic() - start)
            time.sleep(max(min(left, period), 0))
            status = self.debug.status()
            ok     = (status["ltssm_state"] == "U0" and status["transitions"] == 0 and
                self.errors(status) == 0 and status["rx_symbols"] > 0)
            if not ok or left <= period:
                return {
                    "hold"    : round(time.monotonic() - start, 1),
                    "ok"      : ok,
                    "symbols" : status["rx_symbols"],
                    "ppm"     : status["rx_tx_ppm"],
                    "state"   : status["ltssm_state"],
                    "recovery": status["recovery"],
                    "errors"  : self.errors(status),
                }

    def comes_back(self, label, index, states, timeout=2.0):
        """The link left U0: wait for the return through states, then check for errors."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            count, path = self.debug.history()
            names       = [name for _, name in path]
            if names[-len(states):] == states:
                break
        time.sleep(0.02)
        self.debug.clear()
        time.sleep(0.02)
        status = self.debug.status()
        return {
            label    : index,
            "ok"     : names[-len(states):] == states and status["ltssm_state"] == "U0" and
                status["transitions"] == 0 and self.errors(status) == 0,
            "states" : names,
            "us"     : [(t - path[0][0]) & 0xffffffff for t, _ in path],
            "errors" : self.errors(status),
        }

    def recover(self, index):
        self.debug.clear()
        self.bus.regs.main_usb3_recovery.write(1)
        return self.comes_back("recover", index, RECOVERY_STATES)

    def rx_reset(self, index):
        self.debug.clear()
        self.debug.rx_reset()
        return self.comes_back("rx-reset", index, TRAINING_STATES)

    def open(self, seconds):
        self.debug.history_freeze()
        self.debug.clear()
        time.sleep(seconds)
        count, path = self.debug.history()
        states      = sorted(set(name for _, name in path) | {self.state()})
        return {
            "open"       : seconds,
            "ok"         : all(name.startswith("Rx.Detect") for name in states),
            "states"     : states,
            "transitions": count,
        }

# Main ---------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description="Link training without a partner on the UltraScale+ GTH.")
    add_remote_args(parser, csr_csv="build/zcu104/csr.csv")
    parser.add_argument("--count",   default=100, type=int,   help="train/recover/rx-reset: repetitions.")
    parser.add_argument("--seconds", default=10,  type=float, help="hold/open: duration (s).")
    parser.add_argument("command",   choices=["train", "hold", "recover", "rx-reset", "open"])
    args = parser.parse_args()

    bus  = open_remote(args)
    test = SelfTest(bus)
    test.configure(enable=args.command != "open")
    results = []
    def report(result):
        results.append(result["ok"])
        print(json.dumps(result), flush=True)
    try:
        if args.command == "open":
            report(test.open(args.seconds))
        elif args.command == "train":
            for i in range(args.count):
                report(test.train(i))
        elif not test.wait_u0():
            report({"ok": False, "state": test.state()})
        elif args.command == "hold":
            report(test.hold(args.seconds))
        else:
            check = test.recover if args.command == "recover" else test.rx_reset
            for i in range(args.count):
                report(check(i))
    finally:
        test.configure(enable=False)
        bus.close()
    print(json.dumps({"command": args.command, "passed": results.count(True),
        "failed": results.count(False)}))
    sys.exit(0 if results and all(results) else 1)

if __name__ == "__main__":
    main()
