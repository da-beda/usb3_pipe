#
# This file is part of USB3-PIPE project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""LFPS/data detection in the raw RX words (usb3_pipe/datapath.py RXLineDetector): against a model of
its two rules, LFPS bursts over the 10-50MHz range (Table 6-29) with their lengths kept, 8b/10b data
with bit errors, nothing found in electrical idle (noise, constant levels) and data of a receiver at
a wrong rate given up. CDR hold and receiver resets with these detections (RXLineControl)."""

import random
import unittest

from migen import *

from usb3_pipe.coding   import encode_8b10b
from usb3_pipe.datapath import RXLineDetector, RXLineControl

# Helpers ------------------------------------------------------------------------------------------

LATENCY = 4 # Words before a word is seen on lfps/data.

def square(n, half_period):
    """LFPS: n bits of a square wave (half_period in bits, may be fractional)."""
    return [int(i/half_period) & 1 ^ 1 for i in range(n)]

def noise(n, rng, change):
    """Electrical idle: random levels changing with the given probability per bit."""
    level, bits = 0, []
    for _ in range(n):
        level ^= rng.random() < change
        bits.append(int(level))
    return bits

def coded(symbols, rng):
    """8b/10b random data."""
    rd, bits = 0, []
    for _ in range(symbols):
        code, rd = encode_8b10b(rng.randrange(256), 0, rd)
        bits += [(code >> (9 - i)) & 1 for i in range(10)] # abcdei fghj, a first.
    return bits

def detect(bits, limit=4):
    """lfps/data for each word of bits."""
    words = [sum(b << j for j, b in enumerate(bits[i:i+40])) for i in range(0, len(bits) - 39, 40)]
    dut   = RXLineDetector()
    out   = []
    dut.limit.reset = Constant(limit, len(dut.limit)) # From the first cycle on.
    def generator():
        for word in words + [0]*LATENCY:
            yield dut.raw.eq(word)
            yield
            out.append(((yield dut.lfps), (yield dut.data)))
    run_simulation(dut, generator())
    return [[o[i] for o in out[LATENCY:]] for i in range(2)]

def reference(bits, limit=4):
    """The two rules, written over whole words."""
    D          = RXLineDetector
    lfps, data = [], []
    level = slow = flips = keep = good = calm = receiving = age = balance = 0
    bad   = 2 # The registers start as after two words of zeros.
    tail  = [0]*(D.RUN - 1)
    for i in range(0, len(bits) - 39, 40):
        word    = bits[i:i+40]
        stream  = tail + word
        tail    = word[-(D.RUN - 1):]
        changes = sum(a != b for a, b in zip(stream[D.RUN - 2:], stream[D.RUN - 1:]))
        long    = any(len(set(stream[j:j+D.RUN])) == 1 for j in range(40))
        moved   = balance + sum(word) - 20
        wrong   = long or not 0 <= moved <= D.BAND
        balance = min(max(moved, 0), D.BAND)
        # LFPS.
        majority = level if sum(word) == 20 else int(sum(word) > 20)
        age      = 0 if majority != level else age + 1
        if changes > limit or age > D.SPAN:
            slow = flips = 0
        else:
            slow, flips = slow + 1, flips + (majority != level)
        level = majority
        keep  = D.START if (slow >= D.START and flips >= 2) else max(keep - 1, 0)
        lfps.append(int(keep > 0))
        # Data.
        calm = 0 if wrong else calm + 1
        if wrong:
            bad += 1
            if bad == D.LOSS:
                receiving = bad = 0
        elif calm == D.CLEAR:
            bad = 0
        good = 0 if wrong else good + 1
        if good == D.LOCK:
            receiving = 1
        data.append(receiving)
    return lfps, data

def runs(flags):
    """Lengths of the runs of ones."""
    lengths, count = [], 0
    for flag in flags + [0]:
        if flag:
            count += 1
        elif count:
            lengths.append(count)
            count = 0
    return lengths

# Test RX Line Detector ----------------------------------------------------------------------------

class TestRXLineDetector(unittest.TestCase):
    def test_against_reference(self):
        for seed in range(6):
            rng  = random.Random(seed)
            bits = noise(400, rng, 0.5) # Hides the zeros of the reset.
            while len(bits) < 40*400:
                n     = rng.randrange(40, 6000)
                kind  = rng.randrange(5)
                bits += [
                    lambda: square(n, rng.uniform(40, 260)),
                    lambda: noise(n, rng, rng.uniform(0.02, 0.5)),
                    lambda: coded(n//10, rng),
                    lambda: [rng.randrange(2)]*n,
                    lambda: [int(rng.random() < 0.02) ^ b for b in square(n, 120)],
                ][kind]()
            limit = rng.choice([2, 4, 4, 9])
            with self.subTest(seed=seed, limit=limit):
                self.assertTrue(detect(bits, limit) == list(reference(bits, limit))) # No long diff.

    def test_lfps_bursts(self):
        # Shortest and longest Polling.LFPS and a Ping.LFPS (Table 6-30), before noise and before a
        # constant level: each burst found once, its length kept. A constant level looks like the
        # slowest LFPS for SPAN words.
        rng = random.Random(7)
        for mhz in [10, 20.8, 31, 41.7, 50]:
            bursts = [100, 100, 600, 600] if mhz > 20 else [600, 600]
            if mhz in [10, 50]:
                bursts += [1400, 1400]
            bits = []
            for i, ns in enumerate(bursts):
                gap   = 40*40 + rng.randrange(40)
                bits += square(5*ns, 2500/mhz)
                bits += noise(gap, rng, 0.4) if i & 1 else [i >> 1 & 1]*gap
            bits = noise(40*40, rng, 0.4) + bits
            with self.subTest(mhz=mhz):
                lfps, data = detect(bits)
                lengths    = [8*length for length in runs(lfps)]
                self.assertEqual(len(lengths), len(bursts))
                for i, (length, ns) in enumerate(zip(lengths, bursts)):
                    self.assertGreaterEqual(length, ns - 1000/mhz - 16)
                    self.assertLessEqual(length, ns + 16 + (0 if i & 1 else 8*RXLineDetector.SPAN))
                self.assertFalse(any(data))

    def test_data(self):
        # Data found after LOCK words. Bit errors are then accepted, noise and silence end it.
        rng  = random.Random(3)
        LOCK = RXLineDetector.LOCK
        for name, end in [("noise", noise(40*60, rng, 0.4)), ("low", [0]*40*50), ("high", [1]*40*50)]:
            bits = coded(4*(LOCK + 160), rng)
            for i in range(40*(LOCK + 2), len(bits), 5000):
                bits[i] ^= 1
            with self.subTest(end=name):
                lfps, data = detect(noise(40*50, rng, 0.4) + bits + end)
                start      = data.index(1)
                self.assertLessEqual(start, 50 + LOCK + 40) # The balance finds its band first.
                self.assertTrue(all(data[start:50 + LOCK + 160 - 1]))
                self.assertFalse(any(data[-10:]))
                self.assertFalse(any(lfps))

    def test_silence(self):
        # Nothing found in noise, constant levels, a single level change or below 5MHz.
        rng = random.Random(4)
        for name, bits in {
            "low"     : [0]*8000,
            "high"    : [1]*8000,
            "edge"    : [0]*4000 + [1]*4000,
            "4MHz"    : square(20000, 625),
            "noise"   : noise(40*600, rng, 0.5),
            "slower"  : noise(40*600, rng, 0.25),
        }.items():
            with self.subTest(name):
                lfps, data = detect(bits)
                self.assertFalse(any(lfps))
                self.assertFalse(any(data))
        # 0.55 level changes per bit were measured on an open connector of the ZCU104.
        for change in [0.55, 0.65]:
            with self.subTest(change=change):
                lfps, data = reference(noise(40*10000, rng, change))
                self.assertFalse(any(lfps))
                self.assertFalse(any(data))

    def test_wrong_rate(self):
        # Receiver locked 11150ppm below or 79250ppm above the rate of the data (measured on the
        # ZCU104 after noise): data is found from time to time, but not for long.
        bits = coded(40000, random.Random(6))
        for spacing, repeat in [(89.7, 0), (12.6, 2)]:
            slips = {int(i*spacing) for i in range(int(len(bits)/spacing))}
            lfps, data = reference([bit for i, bit in enumerate(bits)
                for _ in range(repeat if i in slips else 1)])
            with self.subTest(spacing=spacing):
                self.assertLess(sum(data), 0.05*len(data))
                self.assertLess(max(runs(data), default=0), 600)

    def test_bit_errors(self):
        # Data stays with one bit error in 10000 bits, at each phase of the symbols in the words.
        rng  = random.Random(7)
        bits = coded(40000, rng)
        for phase in range(10):
            with self.subTest(phase=phase):
                lfps, data = reference([bit ^ (rng.random() < 1e-4) for bit in bits[phase:]])
                self.assertTrue(all(data[400:]))

# Test RX Line Control -----------------------------------------------------------------------------

class TestRXLineControl(unittest.TestCase):
    # In units of 64 cycles.
    GAP, LISTEN, SETTLE = 4, 2, 1
    SYNC   = 2 # Resynchronization of lfps/data.
    PERIOD = 64*(GAP + LISTEN + SETTLE) + RXLineControl.RESET + 4

    def simulate(self, cycles, lfps=(), data=(), restart=(), no_data=()):
        """Outputs for each cycle, with lfps/data/restart set and expect_data cleared in the given
        ranges."""
        line = Record([("lfps", 1), ("data", 1)])
        dut  = RXLineControl(line.lfps, line.data)
        for name, value in [("gap_time", self.GAP), ("listen_time", self.LISTEN),
            ("settle_time", self.SETTLE)]:
            getattr(dut, name).reset = Constant(value, 8)
        names = ["hold", "pma_reset", "lfps", "data", "idle"]
        out   = []
        def generator():
            for n in range(cycles):
                yield line.lfps.eq(any(n in r for r in lfps))
                yield line.data.eq(any(n in r for r in data))
                yield dut.restart.eq(any(n in r for r in restart))
                yield dut.expect_data.eq(not any(n in r for r in no_data))
                yield
                values = []
                for name in names:
                    values.append((yield getattr(dut, name)))
                out.append(values)
        run_simulation(dut, generator())
        out = {name: [values[i] for values in out] for i, name in enumerate(names)}
        for n in range(1, cycles): # idle: one register later.
            self.assertEqual(out["idle"][n], not (out["lfps"][n-1] or out["data"][n-1]))
        return out

    @staticmethod
    def pulses(flags, level=1):
        """(start, length) of each pulse, the last one may be cut."""
        edges = [i for i in range(1, len(flags)) if flags[i] != flags[i-1]] + [len(flags)]
        return [(a, b - a) for a, b in zip(edges, edges[1:]) if flags[a] == level]

    def test_no_signal(self):
        # Data expected but not found: releases of the CDR, each followed by a reset.
        out      = self.simulate(10*self.PERIOD)
        releases = self.pulses(out["hold"], 0)
        resets   = self.pulses(out["pma_reset"])
        self.assertEqual(len(releases), 10)
        self.assertEqual({n for _, n in releases[:-1]}, {64*self.LISTEN + 1})
        self.assertEqual({n for _, n in resets[:-1]},   {RXLineControl.RESET + 1})
        for (start, n), (reset, _) in zip(releases, resets):
            self.assertEqual(reset, start + n)
        self.assertEqual({b - a for (a, _), (b, _) in zip(releases, releases[1:])}, {self.PERIOD})
        self.assertTrue(all(out["idle"]))

    def test_no_data_expected(self):
        # Only LFPS can come: CDR held, all the bursts reported, then released at once for data.
        bursts = [range(n, n + 10) for n in range(200, 6000, 777)]
        out    = self.simulate(7000, lfps=bursts, no_data=[range(6500)])
        self.assertEqual(self.pulses(out["lfps"]), [(b.start + self.SYNC, 10) for b in bursts])
        self.assertTrue(all(out["hold"][:6502]))
        self.assertFalse(any(out["pma_reset"][:6502]))
        self.assertEqual(self.pulses(out["hold"], 0)[0], (6502, 64*self.LISTEN + 1))

    def test_no_data_expected_anymore(self):
        # A release ends early, still followed by a reset.
        start = self.pulses(self.simulate(1000)["hold"], 0)[0][0]
        out   = self.simulate(5000, no_data=[range(start + 50, 5000)])
        self.assertEqual(self.pulses(out["hold"], 0),   [(start, 52)])
        self.assertEqual(self.pulses(out["pma_reset"]), [(start + 52, RXLineControl.RESET + 1)])

    def test_polling(self):
        # LFPS bursts closer than gap_time with data expected: all reported, CDR never released.
        bursts = [range(n, n + 60) for n in range(200, 6000, 310)]
        out    = self.simulate(6000, lfps=bursts)
        self.assertEqual(self.pulses(out["lfps"]), [(b.start + self.SYNC, 60) for b in bursts])
        self.assertTrue(all(out["hold"]))
        self.assertFalse(any(out["pma_reset"]))

    def test_data(self):
        # Data found with the CDR held or released: released until it ends, then reset. It is also
        # followed when it was not expected (or not anymore).
        for start, no_data in [(100, []), (400, []), (100, [range(5000)]), (400, [range(600, 5000)])]:
            with self.subTest(start=start, no_data=no_data):
                out = self.simulate(5000, data=[range(start, 1000)], no_data=no_data)
                self.assertEqual(self.pulses(out["data"]), [(start + self.SYNC + 1, 1000 - start)])
                self.assertFalse(any(out["hold"][start + self.SYNC + 2:1000 + self.SYNC + 2]))
                self.assertEqual(self.pulses(out["pma_reset"])[0], (1000 + self.SYNC + 2,
                    RXLineControl.RESET + 1))
                self.assertEqual(all(out["hold"][1000 + self.SYNC + 2:]), bool(no_data))

    def test_not_trusted(self):
        # LFPS found with the CDR released, or before the receiver settled, is not reported.
        quiet    = self.simulate(3000)
        released = self.pulses(quiet["hold"], 0)
        blind    = 64*(self.LISTEN + self.SETTLE) + RXLineControl.RESET
        out      = self.simulate(3000, lfps=[range(start - self.SYNC, start - self.SYNC + blind)
            for start, _ in released])
        self.assertEqual(out, quiet)

    def test_receiver_reset(self):
        # The control starts again after a reset of the whole receiver.
        out = self.simulate(3000, lfps=[range(2100, 2103), range(2300, 2303)],
            restart=[range(1000, 2200)])
        self.assertTrue(all(out["hold"][1001:2200 + 64*(self.SETTLE + self.GAP)]))
        self.assertFalse(any(out["pma_reset"][1001:2200]))
        self.assertEqual(self.pulses(out["lfps"]), [(2300 + self.SYNC, 3)])

if __name__ == "__main__":
    unittest.main()
