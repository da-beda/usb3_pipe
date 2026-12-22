#
# This file is part of USB3-PIPE project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import random
import unittest

from migen import *

from litex.gen.sim import run_simulation

from usb3_pipe.coding     import encode_8b10b
from usb3_pipe.compliance import CP0Checker, cp0_next_masks, data_symbols_table
from usb3_pipe.scrambling import lfsr_shift, lfsr_value

# Reference line patterns --------------------------------------------------------------------------

def cp0_symbols(n, seed=0xffff):
    lfsr, symbols = seed, []
    for _ in range(n):
        symbols.append((lfsr_value(lfsr), 0))
        lfsr = lfsr_shift(lfsr, 8)
    return symbols

def line_bits(symbols, rd=0):
    """Bits in transmission order (a first)."""
    bits = []
    for d, k in symbols:
        code, rd = encode_8b10b(d, k, rd)
        bits += [int(b) for b in "{:010b}".format(code)]
    return bits

def raw_words(bits):
    return [sum(b << n for n, b in enumerate(bits[i:i+40])) for i in range(0, len(bits) - 39, 40)]

def check(bits, invert=0, stall=False):
    """CP0Checker on the line bits: result and locked history."""
    dut    = CP0Checker()
    words  = raw_words([b ^ invert for b in bits])
    result = {}
    locked = []
    def generator():
        prng = random.Random(0)
        for word in words:
            while stall and prng.random() < 0.3:
                yield dut.valid.eq(0)
                yield dut.data.eq(prng.getrandbits(40))
                yield
            yield dut.valid.eq(1)
            yield dut.data.eq(word)
            yield
            locked.append((yield dut.locked))
        yield dut.valid.eq(0)
        for _ in range(4):
            yield
        for name in ["locked", "offset", "inverted", "words", "errors", "error_words", "losses"]:
            result[name] = (yield getattr(dut, name))
    run_simulation(dut, generator())
    return result, locked

# Test ---------------------------------------------------------------------------------------------

class TestCP0Checker(unittest.TestCase):
    def test_reference(self):
        # Scrambled 00h symbols after a COM (USB 3.2 Appendix B).
        self.assertEqual([d for d, _ in cp0_symbols(8)],
            [0xff, 0x17, 0xc0, 0x14, 0xb2, 0xe7, 0x02, 0x82])
        # Prediction of a word from the previous one, from any LFSR state.
        masks = cp0_next_masks()
        for seed in [0xffff, 0x0001, 0x8000, 0x1234]:
            values = [d for d, _ in cp0_symbols(8, seed)]
            word, expected = [sum(d << (8*i) for i, d in enumerate(values[n:n+4])) for n in [0, 4]]
            self.assertEqual(sum((bin((word >> 16) & m).count("1") & 1) << n
                for n, m in enumerate(masks)), expected)
        # 256 data symbols, 2 codes for the ones with unbalanced or alternate codes.
        table = data_symbols_table()
        self.assertEqual({e & 0xff for e in table if e}, set(range(256)))
        self.assertEqual(table[int("0011111010"[::-1], 2)], 0) # K28.5.

    def test_alignments_and_polarities(self):
        for invert in [0, 1]:
            for skip in range(10):
                with self.subTest(invert=invert, skip=skip):
                    bits = line_bits(cp0_symbols(4*220, seed=0x1d0f + skip))[skip:]
                    result, _ = check(bits, invert)
                    self.assertEqual((result["locked"], result["inverted"]), (1, invert))
                    self.assertEqual((result["offset"] + skip) % 10, 0)
                    self.assertGreater(result["words"], 20)
                    self.assertEqual((result["errors"], result["losses"]), (0, 0))

    def test_errors_counted_once(self):
        bits = line_bits(cp0_symbols(4*400))[3:]
        for word, positions in [(250, [5]), (270, [2, 12]), (300, [21, 22, 23]), (301, [0])]:
            for position in positions:
                bits[40*word + position] ^= 1
        reference, _ = check(line_bits(cp0_symbols(4*400))[3:])
        for stall in [False, True]:
            result, _ = check(bits, stall=stall)
            self.assertEqual(result["locked"], 1)
            self.assertEqual(result["losses"], 0)
            self.assertEqual(result["words"], reference["words"])
            # 1 + 2 + 1 or 2 (bits across two symbols) + 1 symbols.
            self.assertIn(result["errors"], [5, 6])
            self.assertIn(result["error_words"], [4, 5])

    def test_bit_slip(self):
        # A bit lost by the receiver: one loss, then a new alignment without errors.
        bits = line_bits(cp0_symbols(4*700))
        del bits[40*250]
        result, locked = check(bits)
        self.assertEqual((result["locked"], result["losses"]), (1, 1))
        self.assertEqual(result["offset"], 9)
        self.assertLessEqual(result["error_words"], 17)
        self.assertEqual(sum(a != b for a, b in zip(locked, locked[1:])), 3)

    def test_other_patterns_rejected(self):
        prng = random.Random(0)
        n    = 4*300
        ts1  = [(0xbc, 1)]*4 + [(0, 0), (0, 0)] + [(0x4a, 0)]*10
        patterns = {
            "D0.0 not scrambled" : line_bits([(0, 0)]*n),
            "D10.2"              : line_bits([(0x4a, 0)]*n),
            "TS1"                : line_bits((ts1*n)[:n]),
            "K28.5"              : line_bits([(0xbc, 1)]*n),
            "random data"        : line_bits([(prng.getrandbits(8), 0) for _ in range(n)]),
            "random bits"        : [prng.getrandbits(1) for _ in range(10*n)],
            "idle"               : [0]*(10*n),
            "LFPS"               : [(i//120) & 1 for i in range(10*n)],
        }
        for name, bits in patterns.items():
            with self.subTest(pattern=name):
                result, locked = check(bits)
                self.assertEqual(sum(locked), 0)
                self.assertEqual(result["words"], 0)

if __name__ == "__main__":
    unittest.main()
