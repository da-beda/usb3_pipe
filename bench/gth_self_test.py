#!/usr/bin/env python3

#
# This file is part of USB3-PIPE project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Link training without a partner on the UltraScale+ GTH (GTHUSB3SerDes with_self_test, through
litex_server): the data is looped in the transceiver (near-end PMA). So is the LFPS with
--line-detector, else it is looped in the fabric.

Build (PHY only, without the Device Core: the link never leaves U0 by itself):
  ./bench/zcu104.py --onboard-refclk --rx-detect --line-detector --with-serdes-debug --self-test \
    --no-core --build
Run (JSON lines, exit code 1 on a failed check):
  ./bench/gth_self_test.py --csr-csv build/zcu104/csr.csv train --count 100
  ./bench/gth_self_test.py --csr-csv build/zcu104/csr.csv hold --seconds 600
  ./bench/gth_self_test.py --csr-csv build/zcu104/csr.csv recover --count 100
  ./bench/gth_self_test.py --csr-csv build/zcu104/csr.csv rx-reset --count 20
  ./bench/gth_self_test.py --csr-csv build/zcu104/csr.csv open --seconds 10 (Without partner: no training.)
  ./bench/gth_self_test.py --csr-csv build/zcu104/csr.csv crosstalk --count 10 (Nothing connected.)

- train  : link trainings from the PHY reset to U0, with the states and their times. With the line
  detector, each one starts with a receiver reset: the receiver samples the first data at a new phase.
- hold   : U0 without Recovery nor receive error.
- recover: Recovery on request (there is no Link Layer to ask for it) and back to U0.
- rx-reset: receiver reset in U0. No COM aligns the receiver again there: the test asks for a
  Recovery, as a Link Layer does when no Link Command comes. If it asks after more than 25ms, the
  PHY may already have taken the errors for a Warm Reset and train again.
- open   : self test off, nothing connected: the PHY must stay in Rx.Detect with the transceiver
  ready. With the line detector, it must also find neither LFPS nor data.
- crosstalk: line detector only. No loopback, but the PHY transmits Polling.LFPS, then CP0
  (Compliance): the receiver must find neither.

The transmitter replaces its words during electrical idle, seen by the receiver through the near-end
loopback (not on the pins). The replacement is a pattern that looks like data, or zeros with
TX_IDLE_DATA_ZERO (UG576), set through the DRP for the self test with the line detector.

--limit, --gap-time, --listen-time and --settle-time change the settings of the line detector and of
its control (RXLineDetector, RXLineControl) for one run.
"""

import sys
import json
import time
import argparse

from common     import add_remote_args, open_remote # First: repository root on the path.
from usb3_debug import USB3DebugClient, GTDRPClient

NEAR_END_PMA      = 0b010
TX_IDLE_DATA_ZERO = (0x8a, 12, 12) # DRP address, msb, lsb (UG576).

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
        self.with_line = hasattr(bus.regs, "usb3_serdes_debug_rx_line_status")

    def configure(self, enable, loopback=None):
        """Set the self test and the loopback, both only with the PHY in reset."""
        loopback = enable if loopback is None else loopback
        self.debug.reg("phy_reset").write(1)
        self.bus.regs.usb3_serdes_debug_self_test.write(int(enable))
        self.bus.regs.usb3_serdes_debug_loopback.write(NEAR_END_PMA if loopback else 0)
        if self.with_line:
            drp = GTDRPClient(self.bus)
            drp.field(*TX_IDLE_DATA_ZERO, value=int(loopback))
            if drp.field(*TX_IDLE_DATA_ZERO) != int(loopback):
                raise RuntimeError("TX_IDLE_DATA_ZERO did not change.")
        self.rx_reset()
        self.debug.reg("phy_reset").write(0)

    def rx_reset(self):
        """Receiver reset, until the transceiver is ready. The answer also tells that the writes before
        it are done: a busy host can delay them, then send them together."""
        self.debug.rx_reset()
        end = time.monotonic() + 1
        while not self.ready():
            if time.monotonic() > end:
                raise RuntimeError("Transceiver not ready after a receiver reset.")

    def ready(self):
        return bool((self.debug.reg("status").read() >> 8) & 1)

    def line_clear(self):
        if self.with_line:
            self.bus.regs.usb3_serdes_debug_rx_line_clear.write(1)

    def line_counts(self):
        """LFPS bursts, starts of data and receiver resets since line_clear."""
        if not self.with_line:
            return {}
        return {name: getattr(self.bus.regs, f"usb3_serdes_debug_rx_line_{name}_count").read()
            for name in ["lfps", "data", "reset"]}

    @staticmethod
    def found(line):
        return any(line.get(name) for name in ["lfps", "data"])

    def line_settings(self, **settings):
        """Change settings of the line detector and its control, returns the previous values."""
        previous = {}
        for name, value in settings.items():
            reg = getattr(self.bus.regs, f"usb3_serdes_debug_rx_line_{name}")
            previous[name] = reg.read()
            reg.write(value)
        return previous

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
        if self.with_line:
            self.debug.reg("phy_reset").write(1)
            self.rx_reset()
        self.line_clear()
        self.debug.retrain(reset_time=0.001)
        u0          = self.wait_u0()
        count, path = self.debug.history()
        line        = self.line_counts()
        self.debug.clear() # Errors before the lock of the receiver are expected, not after.
        time.sleep(0.02)
        status = self.debug.status()
        names  = [name for _, name in path]
        times  = {name: (t - path[0][0]) & 0xffffffff for t, name in path}
        return {
            "train"  : index,
            "ok"     : u0 and names[-len(TRAINING_STATES):] == TRAINING_STATES and
                names.count("Polling.LFPS") == 1 and
                status["ltssm_state"] == "U0" and status["transitions"] == 0 and
                self.errors(status) == 0 and (not line or line["lfps"] > 1),
            "states" : names,
            "us"     : [times[name] for name in names],
            "errors" : self.errors(status),
            **line,
        }

    @staticmethod
    def errors(status):
        return sum(status[name] for name in ["rx_errors_cycles", "rx_decoder_invalid",
            "rx_code_invalid", "rx_disparity"])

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

    def comes_back(self, label, index, *paths, timeout=2.0):
        """The link left U0: wait for the return through one of the paths, then check for errors."""
        end  = time.monotonic() + timeout
        back = False
        while time.monotonic() < end and not back:
            count, path = self.debug.history()
            names       = [name for _, name in path]
            back        = any(names[-len(states):] == states for states in paths)
        time.sleep(0.02)
        self.debug.clear()
        time.sleep(0.02)
        status = self.debug.status()
        return {
            label    : index,
            "ok"     : back and status["ltssm_state"] == "U0" and status["transitions"] == 0 and
                self.errors(status) == 0,
            "states" : names,
            "us"     : [(t - path[0][0]) & 0xffffffff for t, _ in path],
            "errors" : self.errors(status),
        }

    def recover(self, index):
        self.debug.clear()
        self.bus.regs.main_usb3_recovery.write(1)
        return self.comes_back("recover", index, RECOVERY_STATES)

    def u0_rx_reset(self, index):
        self.debug.clear()
        self.debug.rx_reset()
        self.bus.regs.main_usb3_recovery.write(1)
        return self.comes_back("rx-reset", index, RECOVERY_STATES, TRAINING_STATES)

    def open(self, seconds):
        self.debug.history_freeze()
        self.debug.clear()
        self.line_clear()
        samples, not_ready, end = 0, 0, time.monotonic() + seconds
        while time.monotonic() < end:
            samples   += 1
            not_ready += not self.ready()
            time.sleep(0.01)
        line        = self.line_counts()
        count, path = self.debug.history()
        states      = sorted(set(name for _, name in path) | {self.state()})
        return {
            "open"       : seconds,
            "ok"         : all(name.startswith("Rx.Detect") for name in states) and
                not self.found(line) and not not_ready,
            "states"     : states,
            "transitions": count,
            "samples"    : samples,
            "not_ready"  : not_ready,
            **line,
        }

    def crosstalk(self, index):
        """The PHY transmits LFPS for 360ms, then CP0: what does its own open receiver find?"""
        self.debug.history_freeze()
        result = {"crosstalk": index, "ok": True}
        for name, state, delay in [("lfps_sent", "Polling.LFPS", 0.2), ("cp0_sent", "Compliance", 0.3)]:
            for retry in range(10):
                self.debug.retrain(reset_time=0.001)
                end = time.monotonic() + 1
                while self.state() != state and time.monotonic() < end:
                    pass
                self.line_clear()
                time.sleep(delay)
                in_state = self.state() == state
                line     = self.line_counts()
                # Host too slow: the PHY left the state before the end. Again, unless it found something.
                if in_state or self.found(line):
                    break
            result[name]  = {**line, "retries": retry}
            result["ok"] &= in_state and not self.found(line)
        return result

# Main ---------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description="Link training without a partner on the UltraScale+ GTH.")
    add_remote_args(parser, csr_csv="build/zcu104/csr.csv")
    parser.add_argument("--count",   default=100, type=int,
        help="train/recover/rx-reset/crosstalk: repetitions.")
    parser.add_argument("--seconds", default=10,  type=float, help="hold/open: duration (s).")
    parser.add_argument("--limit",       type=int, help="Level changes allowed in a word of LFPS.")
    parser.add_argument("--gap-time",    type=int, help="CDR hold before a release (512ns).")
    parser.add_argument("--listen-time", type=int, help="CDR release without data (512ns).")
    parser.add_argument("--settle-time", type=int,
        help="Detector ignored after a receiver reset (512ns).")
    parser.add_argument("command",
        choices=["train", "hold", "recover", "rx-reset", "open", "crosstalk"])
    args = parser.parse_args()

    bus  = open_remote(args)
    test = SelfTest(bus)
    settings = {name: getattr(args, name) for name in ["limit", "gap_time", "listen_time",
        "settle_time"] if getattr(args, name) is not None}
    if not test.with_line and (args.command == "crosstalk" or settings):
        raise SystemExit("No line detector in this bitstream (bench/zcu104.py --line-detector).")
    previous = test.line_settings(**settings)
    test.configure(enable=args.command != "open", loopback=args.command not in ["open", "crosstalk"])
    results = []
    def report(result):
        results.append(result["ok"])
        print(json.dumps(result), flush=True)
    try:
        if args.command == "open":
            report(test.open(args.seconds))
        elif args.command == "crosstalk":
            for i in range(args.count):
                report(test.crosstalk(i))
        elif args.command == "train":
            for i in range(args.count):
                report(test.train(i))
        elif not test.wait_u0():
            report({"ok": False, "state": test.state()})
        elif args.command == "hold":
            report(test.hold(args.seconds))
        else:
            check = test.recover if args.command == "recover" else test.u0_rx_reset
            for i in range(args.count):
                report(check(i))
    finally:
        test.configure(enable=False)
        test.line_settings(**previous)
        bus.close()
    print(json.dumps({"command": args.command, "passed": results.count(True),
        "failed": results.count(False)}))
    sys.exit(0 if results and all(results) else 1)

if __name__ == "__main__":
    main()
