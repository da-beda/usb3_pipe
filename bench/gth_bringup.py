#!/usr/bin/env python3

#
# This file is part of USB3-PIPE project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""GTH USB3 bring-up client (serdes-only target, through litex_server).

Examples:
  ./bench/gth_bringup.py --csr-csv build/zcu104_bringup/csr.csv status
  ./bench/gth_bringup.py --csr-csv build/zcu104_bringup/csr.csv oob-check
  ./bench/gth_bringup.py --csr-csv build/zcu104_bringup/csr.csv drp-read 0x63
  ./bench/gth_bringup.py --csr-csv build/zcu104_bringup/csr.csv drp-write 0x63 0x40c0
  ./bench/gth_bringup.py --csr-csv build/zcu104_bringup/csr.csv drp-rmw 0x17 0x180 0x80
  ./bench/gth_bringup.py --csr-csv build/zcu104_bringup/csr.csv lfps-on
  ./bench/gth_bringup.py --csr-csv build/zcu104_bringup/csr.csv loopback near
  ./bench/gth_bringup.py --csr-csv build/zcu104_bringup/csr.csv prbs-on
  ./bench/gth_bringup.py --csr-csv build/zcu104_bringup/csr.csv prbs-check --wait 1
  ./bench/gth_bringup.py --csr-csv build/zcu104_bringup/csr.csv watch --period 0.5
  ./bench/gth_bringup.py --csr-csv build/zcu104_bringup/csr.csv gate01

Expected DRP OOB fields (UG576 / GT Wizard reference):
  0x0063[14]   OOB_PWRUP = 1
  0x0063[13:5] RXOOB_CFG = 9'h006
  0x0017[8:7]  OOBDIVCTL = 2'b01
  0x008A[10]   RXOOB_CLK_CFG = 0 (PMA)
  0x0005[2:0]  RXELECIDLE_CFG = Wizard default (SIGCFG_4)
Optional runtime sweep registers: 0x0067, 0x0068, 0x0118, 0x0119.
"""

import argparse
import json
import time

from common import add_remote_args, open_remote # First: repository root on the path.
from usb3_pipe.gth_bringup import (PATTERN_WORDS, PATTERN_CTRL, evaluate_gate0,
    evaluate_gate1_pattern, evaluate_gate1_loopback, evaluate_cp0, lfps_burst_parameters,
    oob_sweep_plan)

# Status CSR field map (offset -> name/width), from GTHBringup._status.
STATUS_FIELDS = [
    ("serdes_ready",     0, 1),
    ("cplllock",         1, 1),
    ("gtpowergood",      2, 1),
    ("tx_done",          3, 1),
    ("rx_done",          4, 1),
    ("tx_active",        5, 1),
    ("rx_active",        6, 1),
    ("tx_ready",         7, 1),
    ("rx_ready",         8, 1),
    ("rxcdrlock",        9, 1),
    ("txresetdone",     10, 1),
    ("rxresetdone",     11, 1),
    ("rx_elecidle",     12, 1),
    ("rx_idle",         13, 1),
    ("rx_errors",       14, 1),
    ("rx_decode_errors",15, 1),
    ("rx_polarity",     16, 1),
]

OOB_DRP_ADDRS = [0x0005, 0x0017, 0x0063, 0x0067, 0x0068, 0x008A, 0x0118, 0x0119]

BRINGUP_CONTROLS = {
    "com_enable":  "usb3_gth_bringup_com_enable",
    "tx_idle":     "usb3_gth_bringup_tx_idle",
    "lfps_tx":     "usb3_gth_bringup_lfps_tx",
    "rx_cdrhold":  "usb3_gth_bringup_rx_cdrhold",
    "rx_align":    "usb3_gth_bringup_rx_align",
    "rx_polarity": "usb3_gth_bringup_rx_polarity",
    "rx_reset":    "usb3_gth_bringup_rx_reset",
    "prbs_enable": "usb3_gth_bringup_prbs_enable",
    "com_enable":  "usb3_gth_bringup_com_enable",
    "pattern_enable": "usb3_gth_bringup_pattern_enable",
    "freeze":      "usb3_gth_bringup_freeze",
}

SERDES_DEBUG_CONTROLS = {
    "loopback":     "usb3_serdes_debug_loopback",
    "tx_inhibit":   "usb3_serdes_debug_tx_inhibit",
    "tx_polarity":  "usb3_serdes_debug_tx_polarity",
    "drp_sel":      "usb3_serdes_debug_drp_sel",
}

COUNTER_FIELDS = {
    "rx_elecidle_cycles": "usb3_gth_bringup_rx_elecidle_cycles",
    "rx_elecidle_edges":  "usb3_gth_bringup_rx_elecidle_edges",
    "rx_idle_cycles":     "usb3_gth_bringup_rx_idle_cycles",
    "rx_idle_edges":      "usb3_gth_bringup_rx_idle_edges",
    "rx_error_cycles":    "usb3_gth_bringup_rx_error_cycles",
}

# GTHE4 LFPS detectors (images built with --lfps-ports only).
LFPS_DET_FIELDS = {
    "rx_lfps_reset_events":   "usb3_gth_bringup_rx_lfps_reset_events",
    "rx_lfps_u2_exit_events": "usb3_gth_bringup_rx_lfps_u2_exit_events",
    "rx_lfps_u3_wake_events": "usb3_gth_bringup_rx_lfps_u3_wake_events",
}

# Compliance pattern CP0 (images built with --cp0 only).
CP0_FIELDS = {
    "words":       "usb3_gth_bringup_cp0_words",
    "errors":      "usb3_gth_bringup_cp0_errors",
    "error_words": "usb3_gth_bringup_cp0_error_words",
    "losses":      "usb3_gth_bringup_cp0_losses",
}

RX_ERROR_FIELDS = {
    "symbols":         "usb3_serdes_debug_rx_errors_symbols_count",
    "decoder_invalid": "usb3_serdes_debug_rx_errors_decoder_invalid_count",
    "code_invalid":    "usb3_serdes_debug_rx_errors_code_invalid_count",
    "disparity":       "usb3_serdes_debug_rx_errors_disparity_count",
    "bursts":          "usb3_serdes_debug_rx_errors_bursts_count",
    "max_good_run":    "usb3_serdes_debug_rx_errors_max_good_run",
}

PRBS_FIELDS = {
    "tx_words":  "usb3_gth_bringup_prbs_tx_words",
    "rx_words":  "usb3_gth_bringup_prbs_rx_words",
    "rx_packets": "usb3_gth_bringup_prbs_rx_packets",
    "rx_errors": "usb3_gth_bringup_prbs_rx_errors",
}

# Client -------------------------------------------------------------------------------------------

class GTHBringupClient:
    def __init__(self, bus):
        self.bus = bus

    def read(self, name):
        return getattr(self.bus.regs, name).read()

    def write(self, name, value):
        getattr(self.bus.regs, name).write(value)

    def set_control(self, name, value):
        regs = {}
        regs.update(BRINGUP_CONTROLS)
        regs.update(SERDES_DEBUG_CONTROLS)
        if name not in regs:
            raise KeyError(f"Unknown control: {name} (known: {', '.join(sorted(regs))})")
        self.write(regs[name], int(value) & 0xffffffff)

    def counter(self, name):
        return self.read(COUNTER_FIELDS[name])

    def status(self):
        value = self.read("usb3_gth_bringup_status")
        status = {name: (value >> offset) & ((1 << width) - 1)
            for name, offset, width in STATUS_FIELDS}
        status["rxbufstatus"] = self.read("usb3_gth_bringup_rxbufstatus")
        counters = {name: self.counter(name) for name in COUNTER_FIELDS}
        counters.update({name: self.read(reg) for name, reg in LFPS_DET_FIELDS.items()
            if hasattr(self.bus.regs, reg)})
        rx_errors = {name: self.read(reg) for name, reg in RX_ERROR_FIELDS.items()}
        prbs = {name: self.read(reg) for name, reg in PRBS_FIELDS.items()}
        tx_freq = self.read("usb3_serdes_debug_tx_freq_value")
        rx_freq = self.read("usb3_serdes_debug_rx_freq_value")
        freq = {
            "tx_hz": tx_freq,
            "rx_hz": rx_freq,
            "rx_tx_ppm": round(1e6*(rx_freq/max(tx_freq, 1) - 1)) if tx_freq else None,
        }
        return {
            "status": status,
            "rxbufstatus": status.pop("rxbufstatus"),
            "counters": counters,
            "rx_errors": rx_errors,
            "prbs": prbs,
            "freq": freq,
        }

    def has_cp0(self):
        return hasattr(self.bus.regs, "usb3_gth_bringup_cp0_rx")

    def has_rx_detect(self):
        return hasattr(self.bus.regs, "usb3_gth_bringup_rx_detect_start")

    def cp0_status(self):
        value = self.read("usb3_gth_bringup_cp0_status")
        return {"locked": value & 0x1, "inverted": (value >> 1) & 0x1, "offset": (value >> 4) & 0xf,
            **{name: self.read(reg) for name, reg in CP0_FIELDS.items()}}

    def clear(self):
        self.write("usb3_gth_bringup_clear", 1)
        if hasattr(self.bus.regs, "usb3_serdes_debug_rx_errors_clear"):
            self.write("usb3_serdes_debug_rx_errors_clear", 1)

    def drp_read(self, addr, timeout=2.0):
        # DRPControl: start resets the FSM, poll done, read do.
        self.write("usb3_serdes_debug_drp_sel", 1)
        self.write("usb3_serdes_debug_drp_we", 0)
        self.write("usb3_serdes_debug_drp_addr", addr & 0x3ff)
        self.write("usb3_serdes_debug_drp_di", 0)
        self.write("usb3_serdes_debug_drp_start", 1)
        deadline = time.time() + timeout
        while not self.read("usb3_serdes_debug_drp_done"):
            if time.time() > deadline:
                raise TimeoutError(f"DRP read 0x{addr:03x} timeout")
            time.sleep(0.001)
        return self.read("usb3_serdes_debug_drp_do") & 0xffff

    def drp_write(self, addr, value, timeout=2.0):
        self.write("usb3_serdes_debug_drp_sel", 1)
        self.write("usb3_serdes_debug_drp_we", 1)
        self.write("usb3_serdes_debug_drp_addr", addr & 0x3ff)
        self.write("usb3_serdes_debug_drp_di", value & 0xffff)
        self.write("usb3_serdes_debug_drp_start", 1)
        deadline = time.time() + timeout
        while not self.read("usb3_serdes_debug_drp_done"):
            if time.time() > deadline:
                raise TimeoutError(f"DRP write 0x{addr:03x} timeout")
            time.sleep(0.001)
        return self.read("usb3_serdes_debug_drp_do") & 0xffff

def oob_decode(regs):
    """Decode the DRP OOB/electrical-idle registers, with expected-value checks."""
    v63 = regs[0x0063]
    v17 = regs[0x0017]
    v8a = regs[0x008A]
    v05 = regs[0x0005]
    checks = [
        ("OOB_PWRUP (0x0063[14]) = 1", bool(v63 & (1 << 14))),
        ("RXOOB_CFG (0x0063[13:5]) = 0x006", ((v63 >> 5) & 0x1ff) == 0x006),
        ("OOBDIVCTL (0x0017[8:7]) = 0b01", ((v17 >> 7) & 0x3) == 0b01),
        ("RXOOB_CLK_CFG (0x008A[10]) = 0 (PMA)", ((v8a >> 10) & 1) == 0),
    ]
    decoded = {
        "0x0063": {
            "raw": f"0x{v63:04x}",
            "OOB_PWRUP": (v63 >> 14) & 1,
            "RXOOB_CFG": f"0x{(v63 >> 5) & 0x1ff:03x}",
            "reserved_15": (v63 >> 15) & 1,
            "rxout_div_2_0": v63 & 0x7,
        },
        "0x0017": {
            "raw": f"0x{v17:04x}",
            "OOBDIVCTL": (v17 >> 7) & 0x3,
        },
        "0x008A": {
            "raw": f"0x{v8a:04x}",
            "RXOOB_CLK_CFG": (v8a >> 10) & 1,
        },
        "0x0005": {
            "raw": f"0x{v05:04x}",
            "RXELECIDLE_CFG_2_0": v05 & 0x7,
            "note": "Wizard default is SIGCFG_4 (expected runtime readback; no fixed numeric assumption).",
        },
        "0x0067": {"raw": f"0x{regs[0x0067]:04x}"},
        "0x0068": {"raw": f"0x{regs[0x0068]:04x}"},
        "0x0118": {"raw": f"0x{regs[0x0118]:04x}"},
        "0x0119": {"raw": f"0x{regs[0x0119]:04x}"},
        "checks": [{"check": c, "pass": bool(ok)} for c, ok in checks],
        "pass": all(ok for _, ok in checks),
    }
    return decoded

def gth_oob_check(client):
    regs = {addr: client.drp_read(addr) for addr in OOB_DRP_ADDRS}
    return oob_decode(regs)

# Regression gates ---------------------------------------------------------------------------------

def _set_controls_idle(client):
    for name in ["prbs_enable", "pattern_enable", "com_enable", "freeze",
                 "lfps_tx", "tx_polarity", "tx_inhibit", "rx_polarity",
                 "rx_cdrhold", "rx_reset"]:
        client.set_control(name, 0)
    if client.has_cp0():
        client.write("usb3_gth_bringup_cp0_tx", 0)
        client.write("usb3_gth_bringup_cp0_rx", 0)
    client.set_control("rx_align", 1)
    client.set_control("tx_idle", 1)
    client.set_control("loopback", 0)


def run_gate0(client, args):
    status = client.status()
    oob = gth_oob_check(client)
    result = evaluate_gate0(status, oob, sys_clk_freq=args.sys_clk_mhz * 1e6,
                            freq_tol=args.freq_tol)
    print(json.dumps({"gate": "gate0", "pass": result["pass"],
                      "checks": result["checks"], "status": status, "oob": oob}, indent=1))
    return result["pass"]


def run_gate1(client, args):
    _set_controls_idle(client)
    client.clear()
    client.set_control("loopback", 0b001)  # near-PCS loopback
    client.set_control("tx_idle", 0)
    client.set_control("rx_cdrhold", 1)
    client.set_control("rx_align", 1)
    # RX reset pulse.
    client.set_control("rx_reset", 1)
    time.sleep(args.ms / 1000.0)
    client.set_control("rx_reset", 0)
    time.sleep(0.2)
    # COM alignment burst (required for RX word alignment).
    client.set_control("com_enable", 1)
    time.sleep(args.com_ms / 1000.0)
    client.set_control("com_enable", 0)
    time.sleep(0.05)
    # Fixed pattern capture.
    client.set_control("pattern_enable", 1)
    time.sleep(args.pattern_wait)
    client.set_control("freeze", 0)
    time.sleep(0.01)
    client.set_control("freeze", 1)
    time.sleep(0.002)
    hist = [client.read(f"usb3_gth_bringup_rx_hist{i}") for i in range(4)]
    ctrl = client.read("usb3_gth_bringup_rx_hist_ctrl")
    client.set_control("freeze", 0)
    client.set_control("pattern_enable", 0)
    pattern = evaluate_gate1_pattern(hist, ctrl)
    # PRBS packet loopback (off/on reset of generator+checker, as validated on hardware).
    client.set_control("prbs_enable", 1)
    time.sleep(0.2)
    client.set_control("prbs_enable", 0)
    # The transceiver repeats a stale word while the generator is off. A repeated start marker still
    # in flight when the checker restarts counts as errors (~1 restart in 26): replace it with COMs.
    client.set_control("com_enable", 1)
    time.sleep(args.com_ms / 1000.0)
    client.set_control("com_enable", 0)
    time.sleep(0.05)
    client.set_control("prbs_enable", 1)
    time.sleep(args.wait)
    status = client.status()
    loopback = evaluate_gate1_loopback(status)
    client.set_control("prbs_enable", 0)
    # Leave the link safe/idle.
    _set_controls_idle(client)
    result = {"gate": "gate1", "pass": bool(pattern["pass"] and loopback["pass"]),
              "pattern": pattern, "loopback": loopback, "status": status}
    print(json.dumps(result, indent=1))
    return result["pass"]


# Compliance pattern CP0 ----------------------------------------------------------------------------

def run_cp0_check(client, wait_s, loopback=False):
    """Check CP0 on the RX pads (loopback: self-test in near-PCS loopback, with the checker expected
    to find nothing once the generator is stopped)."""
    if not client.has_cp0():
        raise SystemExit("Image built without --cp0.")
    def measure(seconds):
        client.set_control("rx_reset", 1)
        time.sleep(0.01)
        client.set_control("rx_reset", 0)
        time.sleep(0.3)
        client.clear()
        first = client.cp0_status()
        time.sleep(seconds)
        return first, client.cp0_status()

    _set_controls_idle(client)
    try:
        client.write("usb3_gth_bringup_cp0_rx", 1)
        if loopback:
            client.set_control("loopback", 0b001)
            client.set_control("rx_cdrhold", 1)
            client.set_control("tx_idle", 0)
            client.write("usb3_gth_bringup_cp0_tx", 1)
        first, last = measure(wait_s)
        freq = client.status()["freq"]
        stopped = None
        if loopback:
            client.write("usb3_gth_bringup_cp0_tx", 0)
            stopped = measure(0.2)[1]
    finally:
        _set_controls_idle(client)
    result = evaluate_cp0(first, last, stopped)
    result.update({"command": "cp0-loopback" if loopback else "cp0-check", "wait_s": wait_s,
        "status": last, "freq": freq})
    print(json.dumps(result, indent=1))
    return result["pass"]

# Receiver detection --------------------------------------------------------------------------------

def run_rx_detect(client, count):
    """Detect the far-end receiver count times, with the transmitter in electrical idle."""
    if not client.has_rx_detect():
        raise SystemExit("Image built without --rx-detect.")
    _set_controls_idle(client)
    client.clear()
    results = []
    for _ in range(count):
        client.write("usb3_gth_bringup_rx_detect_start", 1)
        deadline = time.monotonic() + 1.0
        while (status := client.read("usb3_gth_bringup_rx_detect_status")) & 0b001:
            if time.monotonic() > deadline:
                raise SystemExit("Receiver detection does not end.")
        results.append(status)
    present   = sum((status >> 1) & 1 for status in results)
    timed_out = sum((status >> 2) & 1 for status in results)
    result = {
        "command":    "rx-detect",
        "detections": client.read("usb3_gth_bringup_rx_detect_count"),
        "present":    present,
        "absent":     count - present - timed_out,
        "timed_out":  timed_out,
        "status":     client.status()["status"],
    }
    # A valid measurement: every detection answered, all with the same result.
    result["pass"] = (result["detections"] == count) and (timed_out == 0) and (present in [0, count])
    print(json.dumps(result, indent=1))
    return result["pass"]

# Gate 2/3 bench helpers ---------------------------------------------------------------------------

def run_lfps_burst(client, pulse_ms, count, gap_ms):
    pulse_s, count, gap_s = lfps_burst_parameters(pulse_ms, count, gap_ms)
    _set_controls_idle(client)
    for i in range(count):
        client.set_control("lfps_tx", 1)
        time.sleep(pulse_s)
        client.set_control("lfps_tx", 0)
        if i < count - 1:
            time.sleep(gap_s)
    # Keep TX safely idle after the burst sequence.
    client.set_control("lfps_tx", 0)
    client.set_control("tx_idle", 1)
    status = client.status()
    result = {
        "command": "lfps-burst",
        "pulse_ms": pulse_ms,
        "count": count,
        "gap_ms": gap_ms,
        "status": status["status"],
        "freq": status["freq"],
    }
    print(json.dumps(result, indent=1))
    return result


def run_oob_sweep(client, dwell_s, keep_last=False, reset_ms=0):
    """reset_ms: RX reset after the DRP writes of each step (0: none)."""
    originals = {addr: client.drp_read(addr) for addr in OOB_DRP_ADDRS}
    plan = oob_sweep_plan(originals)
    rows = []
    for label, regs in plan:
        changes = {}
        for addr, value in regs.items():
            current = client.drp_read(addr)
            if current != value:
                client.drp_write(addr, value)
                changes[f"0x{addr:03x}"] = [f"0x{current:04x}", f"0x{value:04x}"]
        if reset_ms:
            client.set_control("rx_reset", 1)
            time.sleep(reset_ms / 1000.0)
            client.set_control("rx_reset", 0)
            time.sleep(0.2)
        client.clear()
        if dwell_s > 0:
            time.sleep(dwell_s)
        status = client.status()
        decoded = oob_decode(regs)
        rows.append({
            "config": label,
            "writes": changes,
            "oob_pass": decoded["pass"],
            "checks": decoded["checks"],
            "rx_elecidle": status["status"]["rx_elecidle"],
            "rx_idle": status["status"]["rx_idle"],
            "rx_errors": status["status"]["rx_errors"],
            "rx_decode_errors": status["status"]["rx_decode_errors"],
            "rxcdrlock": status["status"]["rxcdrlock"],
            "counters": status["counters"],
        })
    restored = True
    if not keep_last:
        for addr, value in originals.items():
            if client.drp_read(addr) != value:
                client.drp_write(addr, value)
            if client.drp_read(addr) != value:
                restored = False
    print(json.dumps({
        "command": "oob-sweep",
        "dwell_s": dwell_s,
        "restored": restored if not keep_last else False,
        "kept_last": bool(keep_last),
        "rows": rows,
    }, indent=1))
    return restored or keep_last


# Main ---------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description="GTH USB3 bring-up client.")
    add_remote_args(parser, csr_csv="build/zcu104_bringup/csr.csv")
    parser.add_argument("--period", default=0.5, type=float, help="Watch polling period (s).")
    parser.add_argument("--count",  default=1,   type=int, help="Watch iterations (0: infinite).")
    parser.add_argument("--wait",   default=1.0, type=float, help="Wait time (s) after prbs-on/reset.")
    parser.add_argument("--ms",     default=1.0, type=float, help="RX reset pulse time (ms).")
    parser.add_argument("--com-ms", default=50.0, type=float, help="COM alignment burst time (ms).")
    parser.add_argument("--pattern-wait", default=0.05, type=float, help="Pattern capture wait (s).")
    parser.add_argument("--sys-clk-mhz", default=125.0, type=float, help="System clock (MHz) for frequency-meter check.")
    parser.add_argument("--freq-tol", default=0.02, type=float, help="Frequency-meter relative tolerance.")
    parser.add_argument("--burst-ms", default=1.0, type=float, help="LFPS burst pulse width (ms).")
    parser.add_argument("--bursts", default=1, type=int, help="Number of LFPS bursts for lfps-burst.")
    parser.add_argument("--burst-gap-ms", default=1.0, type=float, help="Gap between LFPS bursts (ms).")
    parser.add_argument("--sweep-dwell", default=0.25, type=float, help="Observation time per oob-sweep row (s).")
    parser.add_argument("--sweep-reset-ms", default=0, type=float, help="RX reset after each oob-sweep row writes (ms, 0: none).")
    parser.add_argument("--sweep-keep", action="store_true", help="Leave the last oob-sweep configuration active.")
    parser.add_argument("--detections", default=10, type=int, help="Number of receiver detections for rx-detect.")
    parser.add_argument("--json",   action="store_true", help="JSON output (for commands with text).")
    parser.add_argument("commands", nargs="+", help=(
        "Commands: status, watch, clear, get <name>, set <name> <value>, lfps-on, lfps-off, "
        "loopback <off|near|N>, prbs-on, prbs-off, prbs-check, rx-reset, rx-cdrhold <0|1>, "
        "drp-read <addr>, drp-write <addr> <value>, drp-rmw <addr> <mask> <value>, "
        "oob-check, drp-dump [path], gate0, gate1, gate01, lfps-burst, oob-sweep, "
        "cp0-check, cp0-loopback, rx-detect"))
    args = parser.parse_args()

    bus = open_remote(args)
    client = GTHBringupClient(bus)

    def print_status():
        print(json.dumps(client.status(), indent=1))

    try:
        cmds = args.commands
        i = 0
        while i < len(cmds):
            cmd = cmds[i]
            i += 1
            if cmd == "status":
                print_status()
            elif cmd == "watch":
                last = None
                n = 0
                try:
                    while True:
                        s = client.status()
                        key = {k: v for k, v in s.items() if k != "time"}
                        if key != last:
                            print(json.dumps(s), flush=True)
                            last = key
                        n += 1
                        if args.count and n >= args.count:
                            break
                        time.sleep(args.period)
                except KeyboardInterrupt:
                    pass
            elif cmd == "clear":
                client.clear()
                print_status()
            elif cmd == "get":
                name = cmds[i]; i += 1
                print(json.dumps({name: client.read(name)}))
            elif cmd == "set":
                name = cmds[i]; value = int(cmds[i + 1], 0); i += 2
                client.set_control(name, value)
                print(f"{name} = {value}")
            elif cmd == "lfps-on":
                client.set_control("tx_idle", 1)
                client.set_control("lfps_tx", 1)
                print_status()
            elif cmd == "lfps-off":
                client.set_control("lfps_tx", 0)
                client.set_control("tx_idle", 1)
                print_status()
            elif cmd == "loopback":
                arg = cmds[i]; i += 1
                names = {"off": 0, "near": 0b010, "near-pma": 0b010, "near-pcs": 0b001}
                value = names.get(arg.lower(), None)
                if value is None:
                    value = int(arg, 0)
                client.set_control("loopback", value)
                print(f"loopback = {value} (0b{value:03b})")
            elif cmd == "prbs-on":
                client.set_control("prbs_enable", 1)
                time.sleep(args.wait)
                print(json.dumps(client.status()["prbs"]))
            elif cmd == "prbs-off":
                client.set_control("prbs_enable", 0)
                print(json.dumps(client.status()["prbs"]))
            elif cmd == "prbs-check":
                time.sleep(args.wait)
                print(json.dumps(client.status()["prbs"]))
            elif cmd == "rx-reset":
                client.set_control("rx_reset", 1)
                time.sleep(args.ms/1000.0)
                client.set_control("rx_reset", 0)
                time.sleep(args.wait)
                print_status()
            elif cmd == "rx-cdrhold":
                arg = cmds[i]; i += 1
                client.set_control("rx_cdrhold", int(arg, 0))
                print(f"rx_cdrhold = {arg}")
            elif cmd == "lfps-burst":
                run_lfps_burst(client, args.burst_ms, args.bursts, args.burst_gap_ms)
            elif cmd in ("cp0-check", "cp0-loopback"):
                if not run_cp0_check(client, args.wait, loopback=(cmd == "cp0-loopback")):
                    raise SystemExit(1)
            elif cmd == "rx-detect":
                if not run_rx_detect(client, args.detections):
                    raise SystemExit(1)
            elif cmd == "oob-sweep":
                if not run_oob_sweep(client, args.sweep_dwell, args.sweep_keep, args.sweep_reset_ms):
                    raise SystemExit(1)
            elif cmd == "drp-read":
                addr = int(cmds[i], 0); i += 1
                value = client.drp_read(addr)
                print(f"0x{addr:03x}: 0x{value:04x}")
            elif cmd == "drp-write":
                addr = int(cmds[i], 0); value = int(cmds[i + 1], 0); i += 2
                client.drp_write(addr, value)
                readback = client.drp_read(addr)
                print(f"0x{addr:03x}: wrote 0x{value & 0xffff:04x}, readback 0x{readback:04x}")
            elif cmd == "drp-rmw":
                addr = int(cmds[i], 0)
                mask = int(cmds[i + 1], 0)
                value = int(cmds[i + 2], 0)
                i += 3
                old = client.drp_read(addr)
                new = (old & ~mask) | (value & mask)
                client.drp_write(addr, new)
                readback = client.drp_read(addr)
                print(f"0x{addr:03x}: 0x{old:04x} -> 0x{new:04x}, readback 0x{readback:04x}")
                if readback != (new & 0xffff):
                    raise SystemExit(f"DRP RMW readback mismatch: expected 0x{new & 0xffff:04x}")
            elif cmd == "oob-check":
                result = gth_oob_check(client)
                print(json.dumps(result, indent=1))
                if not result["pass"]:
                    raise SystemExit(1)
            elif cmd == "gate0":
                if not run_gate0(client, args):
                    raise SystemExit(1)
            elif cmd == "gate1":
                if not run_gate1(client, args):
                    raise SystemExit(1)
            elif cmd == "gate01":
                if not run_gate0(client, args) or not run_gate1(client, args):
                    raise SystemExit(1)
            elif cmd == "drp-dump":
                if i < len(cmds) and not cmds[i].startswith("drp-"):
                    path = cmds[i]; i += 1
                else:
                    path = None
                dump = {f"0x{a:03x}": client.drp_read(a) for a in range(0x000, 0x100)}
                if path:
                    json.dump(dump, open(path, "w"), indent=1)
                    print(f"DRP dump written to {path}")
                else:
                    print(json.dumps(dump, indent=1))
            else:
                raise SystemExit(f"Unknown command: {cmd}")
    finally:
        bus.close()

if __name__ == "__main__":
    main()
