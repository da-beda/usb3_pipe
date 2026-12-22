#
# This file is part of USB3-PIPE project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""USB3 Gen 1 compliance pattern CP0 (USB 3.2 6.4.4): RX checker on raw transceiver words.

A Host port in Compliance mode sends CP0 without any partner: a known 5Gbps signal to measure a
receiver before the LFPS/link training work. CP0 is scrambled D0.0 without SKP Ordered Sets nor any
K-code. There is no comma: the transceiver cannot align the symbols, the checker does it.
"""

from migen import *

from litex.gen import *

from usb3_pipe.coding     import encode_8b10b
from usb3_pipe.scrambling import lfsr_advance, lfsr_xor

# Helpers ------------------------------------------------------------------------------------------

def data_symbols_table():
    """1024 entries (received 10-bit code, first bit in bit 0): data byte | 0x100 when the code is
    a data symbol (any running disparity), else 0 (K-code or invalid)."""
    table = [0]*1024
    for d in range(256):
        for rd in [0, 1]:
            code, _ = encode_8b10b(d, 0, rd)
            table[int("{:010b}".format(code)[::-1], 2)] = 0x100 | d
    return table

def cp0_next_masks():
    """CP0 word (32 bits: 4 descrambled 00h symbols, the LFSR output) from the previous one: masks
    over the 16 last bits of the previous word, that define the LFSR state."""
    # Last 16 output bits and 32 next ones, as masks over the LFSR state 16 shifts before the end of
    # the previous word.
    masks = [1 << n for n in range(16)]
    outs  = []
    for _ in range(16 + 32):
        outs.append(masks[15])
        masks = lfsr_advance(masks)
    # Inversion (GF(2)): state bits from the 16 last bits.
    rows = [(outs[i], 1 << i) for i in range(16)]
    for bit in range(16):
        pivot = next(i for i in range(bit, 16) if (rows[i][0] >> bit) & 0x1)
        rows[bit], rows[pivot] = rows[pivot], rows[bit]
        for i in range(16):
            if i != bit and (rows[i][0] >> bit) & 0x1:
                rows[i] = (rows[i][0] ^ rows[bit][0], rows[i][1] ^ rows[bit][1])
    result = []
    for out in outs[16:]:
        mask = 0
        for bit in range(16):
            if (out >> bit) & 0x1:
                mask ^= rows[bit][1]
        result.append(mask)
    return result

# CP0 Checker --------------------------------------------------------------------------------------

class CP0Checker(LiteXModule):
    """CP0 Checker

    data: raw 40-bit transceiver words (8b/10b decoder and comma alignment disabled), first received
    bit in bit 0, all the logic in the sys clock domain (rename it to the transceiver RX clock).

    Searches the bit alignment (10) and the polarity (2): each try needs lock_words consecutive words
    predicted from the previous one. Once locked, the expected words come from the checker's own LFSR
    (an error is counted once), until unlock_words consecutive words have errors: a loss, then a new
    search. The errors of these last words are in the counters.

    The checker compares symbols: a symbol with several bit errors counts once. The running disparity
    is not checked.
    """
    def __init__(self, lock_words=16, unlock_words=16):
        self.enable   = Signal(reset=1)
        self.clear    = Signal()   # i: Clear the counters (the lock is kept).
        self.valid    = Signal(reset=1)
        self.data     = Signal(40)

        self.locked      = Signal()   # o
        self.offset      = Signal(4)  # o: Bit alignment (0-9).
        self.inverted    = Signal()   # o: Polarity inversion.
        self.words       = Signal(48) # o: Words (4 symbols) checked.
        self.errors      = Signal(32) # o: Symbols with errors.
        self.error_words = Signal(32) # o: Words with errors.
        self.losses      = Signal(16) # o: Losses of lock.

        # # #

        # Symbols alignment/polarity.
        data_d = Signal(40)
        word   = Signal(40)
        window = Cat(data_d, self.data)
        self.sync += If(self.valid,
            data_d.eq(self.data),
            Case(self.offset, {i: word.eq(window[i:i+40] ^ Replicate(self.inverted, 40))
                for i in range(10)}),
        )

        # Symbols decoding (block RAMs).
        table   = data_symbols_table()
        symbol  = Signal(32)
        is_data = Signal(4)
        for i in range(4):
            mem  = Memory(9, 1024, init=table, name=f"cp0_decoder{i}")
            port = mem.get_port(has_re=True)
            self.specials += mem, port
            self.comb += [
                port.adr.eq(word[10*i:10*(i+1)]),
                port.re.eq(self.valid),
                symbol[8*i:8*(i+1)].eq(port.dat_r[:8]),
                is_data[i].eq(port.dat_r[8]),
            ]

        # Words prediction/comparison.
        expected = Signal(32)
        source   = Signal(32)
        good     = Signal(4)
        self.comb += [
            source.eq(Mux(self.locked, expected, symbol)),
            [good[i].eq(is_data[i] & (symbol[8*i:8*(i+1)] == expected[8*i:8*(i+1)]))
                for i in range(4)],
        ]
        self.sync += If(self.valid,
            expected.eq(Cat(*[lfsr_xor(source[16:], mask) for mask in cp0_next_masks()]))
        )

        # Search/Lock.
        settle = Signal(max=8)
        run    = Signal(max=max(lock_words, unlock_words))
        next_try = [
            settle.eq(4),
            run.eq(0),
            If(self.offset == 9,
                self.offset.eq(0),
                self.inverted.eq(~self.inverted)
            ).Else(
                self.offset.eq(self.offset + 1)
            )
        ]
        self.sync += [
            If(~self.enable,
                self.locked.eq(0),
                settle.eq(4),
                run.eq(0)
            ).Elif(self.valid,
                If(settle != 0,
                    settle.eq(settle - 1)
                ).Elif(~self.locked,
                    # A null LFSR (constant D0.0) also predicts itself.
                    If((good == 0xf) & (symbol[16:] != 0),
                        run.eq(run + 1),
                        If(run == (lock_words - 1),
                            self.locked.eq(1),
                            run.eq(0)
                        )
                    ).Else(
                        *next_try
                    )
                ).Elif(good == 0xf,
                    run.eq(0)
                ).Else(
                    run.eq(run + 1),
                    If(run == (unlock_words - 1),
                        self.locked.eq(0),
                        *next_try
                    )
                )
            )
        ]

        # Counters.
        good_d  = Signal(4, reset=0xf)
        count   = Signal()
        loss    = Signal()
        loss_d  = Signal()
        checked = Signal()
        self.comb += [
            checked.eq(self.enable & self.valid & self.locked & (settle == 0)),
            loss.eq(checked & (good != 0xf) & (run == (unlock_words - 1))),
        ]
        self.sync += [
            count.eq(checked),
            good_d.eq(good),
            loss_d.eq(loss),
            If(self.clear,
                self.words.eq(0),
                self.errors.eq(0),
                self.error_words.eq(0),
                self.losses.eq(0)
            ).Else(
                If(count,
                    self.words.eq(self.words + 1),
                    self.errors.eq(self.errors + Reduce("ADD", [~good_d[i] & 0x1 for i in range(4)])),
                    self.error_words.eq(self.error_words + (good_d != 0xf))
                ),
                If(loss_d, self.losses.eq(self.losses + 1))
            )
        ]
