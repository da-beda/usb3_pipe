#
# This file is part of USB3-PIPE project.
#
# Copyright (c) 2019-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""USB3 SerDes (USB 3.2 chapter 6): LiteICLink transceivers (Artix7 GTP/Kintex7 GTX/UltraScale+
GTY/Gowin GW5AST/GW5AT GTR12/Lattice ECP5-5G DCU) at 5Gbps, 10Gbps on the GTY and the GTR12 with
gen2_capable (Gen 2, raw transceiver words), with the TX/RX datapaths (usb3_pipe/datapath.py) and
LFPS (TX pattern/electrical idle, filtered RX electrical idle, RX decode errors).
"""

from migen import *
from migen.genlib.cdc import PulseSynchronizer, MultiReg
from migen.genlib.resetsync import AsyncResetSynchronizer

from litex.gen import *
from litex.gen.genlib.misc import WaitTimer

from litex.soc.cores.code_8b10b import Decoder
from litex.soc.interconnect     import stream

from liteiclink.serdes.common import DRPInterface, DRPMux

from usb3_pipe.common   import Buffer
from usb3_pipe.datapath import RXErrorSubstitution, RXErrorMonitor, RXIdleFilter
from usb3_pipe.datapath import RXLineDetector, RXLineControl
from usb3_pipe.datapath import TXDatapath, RXDatapath, RXSKPChecker

# USB3 Serializer/Deserializer ---------------------------------------------------------------------

class USB3SerDes(LiteXModule):
    """USB3 SerDes on a LiteICLink transceiver.

    Common part of the transceivers: 5Gbps, 20-bit (or 40-bit) with 8b/10b, TX/RX buffers (no clock
    aligner, word alignment done in the RX datapath), TX/RX datapaths (SKP insertion/removal, CDC,
    word alignment), LFPS (TX pattern/electrical idle, filtered RX electrical idle), RX decode
    errors (Warm Reset LFPS detection) and timing constraints. Transceivers specific parts (PLL,
    USB3 parameters overrides, electrical idle/OOB signals) are done by the subclasses.
    """
    def __init__(self):
        # SerDes interface (used by USB3PIPE/USB3PHY/LFPSUnit/debug, also implemented by the
        # simulation models: test/model/gt.py, sim.py).
        self.sink   = stream.Endpoint([("data", 32), ("ctrl", 4)])
        self.source = stream.Endpoint([("data", 32), ("ctrl", 4)])

        self.enable = Signal(reset=1) # i
        self.ready  = Signal()        # o

        self.tx_polarity = Signal()   # i
        self.tx_idle     = Signal()   # i
        self.tx_pattern  = Signal(20) # i
        self.tx_lfps     = Signal()   # i: LFPS burst, transmit tx_pattern raw.

        self.rx_polarity = Signal()   # i
        self.rx_idle     = Signal()   # o
        self.rx_errors   = Signal()   # o: RX decode errors (Warm Reset LFPS detection).
        self.rx_errors_hold   = Signal() # i: rx_errors held at 1 (RX re-initialization in progress).
        self.rx_decode_errors = Signal() # o: RX decode errors only (no hold, no transceiver errors).

        self.tx_skp_enable = Signal(reset=1) # i
        self.rx_align      = Signal()        # i
        self.rx_reset      = Signal()        # i: RX re-initialization (PMA/CDR/PCS reset sequence).
        self.rx_reinit     = Signal()        # RX re-initialization request of the SerDes itself
                                             # (ex: rate change).
        self.tx_reinit     = Signal()        # TX re-initialization request of the SerDes itself
                                             # (ex: lane reconfiguration).

        # Receiver detection (USB 3.2 6.11, rx_detect_capable SerDes): far-end receiver termination
        # seen by the transmitter, in electrical idle.
        self.rx_detect_capable = False
        self.rx_detect         = Signal() # i: Detection request, held until rx_detect_done.
        self.rx_detect_done    = Signal() # o: Detection completed (pulse).
        self.rx_detect_present = Signal() # o: Far-end receiver present (with rx_detect_done).

        self.rx_idle_stretch = 0    # rx_idle stretch (cycles) of the RX idle filter (add_lfps).
        self.xcvr_name       = None # Transceiver submodule name (add_transceiver).

        # Gen 2 (gen2_capable SerDes): 10Gbps line rate and raw transceiver words (Gen2PIPE).
        self.gen2_capable   = False
        self.rate_10g       = Signal()   # i: 10Gbps line rate.
        self.gen2_tx_enable = Signal()   # i: Transmit gen2_tx_data (raw words, 8b/10b bypassed).
        self.gen2_tx_data   = Signal(40) # i: Raw TX words (tx clock domain, bit 0 first).
        self.gen2_rx_data   = Signal(40) # o: Raw RX words (rx clock domain, bit 0 first).
        self.gen2_rx_errors = Signal()   # i: Gen 2 RX errors (block alignment lost, sys clock
                                         #    domain), rx_errors at 10Gbps (no 8b/10b decode
                                         #    errors).

    def get_refclk(self, refclk_pads, buffer="IBUFDS_GTE2"):
        """Transceiver reference clock: from dedicated pads (buffer) or a fabric clock."""
        if isinstance(refclk_pads, (Signal, ClockSignal)):
            return refclk_pads
        refclk = Signal()
        self.specials += Instance(buffer,
            i_CEB = 0,
            i_I   = refclk_pads.p,
            i_IB  = refclk_pads.n,
            o_O   = refclk
        )
        return refclk

    def add_transceiver(self, name, xcvr_cls, pll, tx_pads, rx_pads, sys_clk_freq, data_width=20,
        rx_rom_style="distributed", **kwargs):
        """Transceiver channel (added as name) with the TX/RX datapaths (data_width: 20 or 40 bits,
        2 or 4 symbols per transceiver clock cycle, rx_rom_style: see add_xcvr_datapath, kwargs:
        extra transceiver parameters)."""
        xcvr = xcvr_cls(pll, tx_pads, rx_pads, sys_clk_freq, **kwargs,
            data_width       = data_width,
            clock_aligner    = False,
            tx_buffer_enable = True,
            rx_buffer_enable = True,
            tx_polarity      = self.tx_polarity,
            rx_polarity      = self.rx_polarity)
        # Comma alignment on any byte: USB3 Ordered Sets start with consecutive COMs (4 for the
        # TS1/TS2), with 2 symbols per word half of them are on odd bytes. Aligning commas on even
        # bytes only (LiteICLink default) made the aligner slide on every Ordered Set when the first
        # COM was received on an odd byte (ex: after a U3 exit), duplicating/dropping a symbol each
        # time: no TS1/TS2 detected. The bytes rotation is handled by the RXWordAligner.
        getattr(xcvr, name + "_params").update(p_ALIGN_COMMA_WORD=1)
        return self.add_xcvr_datapath(name, xcvr, data_width, rx_rom_style=rx_rom_style)

    def add_xcvr_datapath(self, name, xcvr, data_width, rx_disparity_check=True, tx_cdc=True,
        tx_input_register=False, rx_rom_style="distributed"):
        """TX/RX datapaths of a LiteICLink transceiver (added as name): 8b/10b stream endpoints,
        SKP insertion/removal, CDC, word alignment, RX errors substitution (rx_rom_style: 8b/10b
        checker ROM style)."""
        self.add_module(name=name, module=xcvr)
        self.xcvr_name = name
        xcvr.add_stream_endpoints()
        phy_dw = 8*(data_width//10)
        self.tx_datapath     = tx_datapath     = TXDatapath("tx", phy_dw=phy_dw, with_cdc=tx_cdc,
            with_input_register=tx_input_register)
        self.rx_substitution = rx_substitution = RXErrorSubstitution(xcvr, "rx",
            with_disparity=rx_disparity_check, rom_style=rx_rom_style)
        self.rx_buffer       = rx_buffer       = ClockDomainsRenamer("rx")(
            Buffer(rx_substitution.source.description, pipe_ready=True)) # Timings.
        self.rx_datapath     = rx_datapath     = RXDatapath("rx", phy_dw=phy_dw)
        self.comb += [
            xcvr.tx_enable.eq(self.enable & ~self.tx_reinit),
            xcvr.rx_enable.eq(self.enable & ~self.rx_reset & ~self.rx_reinit),
            self.ready.eq(xcvr.tx_ready & xcvr.rx_ready),
            xcvr.rx_align.eq(self.rx_align),
            self.sink.connect(tx_datapath.sink),
            tx_datapath.skp_enable.eq(self.tx_skp_enable),
            tx_datapath.source.connect(xcvr.sink),
            xcvr.source.connect(rx_substitution.sink),
            rx_substitution.source.connect(rx_buffer.sink),
            rx_buffer.source.connect(rx_datapath.sink),
            rx_datapath.source.connect(self.source),
        ]
        return xcvr

    def add_lfps(self, xcvr, rx_idle, rx_idle_burst_cycles=1, rx_errors_extra=None):
        """LFPS: TX pattern, filtered RX electrical idle (from the transceiver's OOB detector, non-idle
        spikes shorter than rx_idle_burst_cycles rejected) and RX decode errors (Warm Reset LFPS
        detection; rx_errors_extra: other RX errors, rx clock domain)."""
        self.comb += [
            xcvr.tx_produce_pattern.eq(self.tx_lfps | (self.tx_pattern != 0)),
            # Constant words.
            xcvr.tx_pattern.eq(Replicate(self.tx_pattern[0], len(xcvr.tx_pattern))),
        ]
        self.rx_idle_filter  = RXIdleFilter(rx_idle, burst_cycles=rx_idle_burst_cycles)
        self.rx_idle_stretch = self.rx_idle_filter.stretch_cycles
        self.comb += self.rx_idle.eq(self.rx_idle_filter.idle)
        self.rx_error_monitor = RXErrorMonitor(xcvr.decoders, clock_domain="rx",
            extra=rx_errors_extra)
        # At 10Gbps (Gen 2, raw 128b/132b words), the 8b/10b decode errors are always set: Gen 2 RX
        # errors (block alignment lost) instead (a Warm Reset LFPS on a Gen 2 link would otherwise
        # be detected after tResetDelay in U0).
        # rx_errors_hold: rx_errors held during a RX re-initialization (Gen 1x2 lanes RX errors
        # re-initializations, see USB3PHY.add_rx_errors_monitors).
        self.comb += self.rx_errors.eq(Mux(self.rate_10g, self.gen2_rx_errors,
            self.rx_error_monitor.errors) | self.rx_errors_hold)
        # rx_decode_errors: the Gen 1x2 RX errors re-initializations input, without the transceiver
        # errors (rx_errors_extra): a GTR12 lane without RX words (CDR not locked) would otherwise be
        # re-initialized every ~110us, each re-initialization restarting the stall.
        self.comb += self.rx_decode_errors.eq(Mux(self.rate_10g, self.gen2_rx_errors,
            self.rx_error_monitor.decode_errors))

    def add_timing_constraints(self, platform, sys_clk, xcvr, with_tx=True):
        """Transceiver TX/RX clocks constraints (with_tx: False when the TX clock is shared with
        another transceiver, already constrained)."""
        if with_tx:
            platform.add_period_constraint(xcvr.cd_tx.clk, 1e9/xcvr.tx_clk_freq)
        platform.add_period_constraint(xcvr.cd_rx.clk, 1e9/xcvr.rx_clk_freq)
        platform.add_false_path_constraints(sys_clk, xcvr.cd_tx.clk, xcvr.cd_rx.clk)

    def add_rx_skp_checker(self):
        """SKP runs of odd length at the SKP removal input (RXSKPChecker), rx_skp_odd pulse in sys.
        Added by USB3PHY(lanes=2): a lane shifted from the other lane in U0."""
        rx_cd = getattr(self, "rx_cd", "rx")
        self.rx_skp_odd     = Signal() # o: Odd SKP run (sys pulse).
        self.rx_skp_checker = ClockDomainsRenamer(rx_cd)(
            RXSKPChecker(self.rx_datapath.skip_remover.sink))
        self.rx_skp_ps      = PulseSynchronizer(rx_cd, "sys")
        self.comb += [
            self.rx_skp_ps.i.eq(self.rx_skp_checker.odd),
            self.rx_skp_odd.eq(self.rx_skp_ps.o),
        ]

# Xilinx Kintex7 USB3 Serializer/Deserializer ------------------------------------------------------

class K7USB3SerDes(USB3SerDes):
    """Kintex7 GTX USB3 SerDes (Channel PLL)."""
    def __init__(self, platform, sys_clk, sys_clk_freq, refclk_pads, refclk_freq, tx_pads, rx_pads):
        USB3SerDes.__init__(self)

        # # #

        from liteiclink.serdes.gtx_7series import GTXChannelPLL, GTX

        # PLL / Transceiver ------------------------------------------------------------------------
        self.pll = pll = GTXChannelPLL(self.get_refclk(refclk_pads), refclk_freq, 5e9)
        gtx = self.add_transceiver("gtx", GTX, pll, tx_pads, rx_pads, sys_clk_freq)

        # Override GTX RX settings for USB3 --------------------------------------------------------
        # USB3 links have independent clocks and the host uses SSC (0/-5000ppm, 33kHz), settings
        # from the Xilinx 7-Series Transceivers Wizard (SATA, SSC) and PCIe Gen2 (pcie_7x) GT
        # wrappers:
        # - RXCDR_CFG: SSC tolerant CDR settings (RXOUT_DIV=1).
        # - RXCDR_HOLD_DURING_EIDLE/RX_DFE_LPM_HOLD_DURING_EIDLE: the CDR/LPM keep their state
        #   during Electrical Idle/LFPS.
        # - LPM mode (as PCIe Gen1/Gen2).
        # - RX_CM_SEL/RX_CM_TRIM: Programmable, 800mV.
        assert pll.config['d'] == 1 # 5Gbps.
        gtx.gtx_params.update(
            p_RXCDR_CFG                    = 0x03_8000_8BFF_4010_0008,
            p_RXCDR_HOLD_DURING_EIDLE      = 0b1,
            p_RX_DFE_LPM_HOLD_DURING_EIDLE = 0b1,
            p_RX_DFE_LPM_CFG               = 0x0904,
            i_RXLPMEN                      = 0b1,
            p_RX_CM_SEL                    = 0b11,
            p_RX_CM_TRIM                   = 0b010,
            p_PMA_RSV                      = 0x00018480,
            p_PMA_RSV2                     = 0x2050,
        )

        # Override GTX TX termination for USB3 (800 mV Term Voltage) -------------------------------
        gtx.gtx_params.update(
            i_TXDIFFCTRL = 0b1100,
        )

        # Override GTX parameters/signals for USB3 LFPS --------------------------------------------
        # PCS_RSVD_ATTR: OOB powered up (bit 8), OOB clock from CLKRSVD[0] (bit 3).
        rx_idle = Signal()
        gtx.gtx_params.update(
            p_PCS_RSVD_ATTR    = 0x000000000108,
            p_RXOOB_CFG        = 0b0000110,
            i_CLKRSVD          = ClockSignal("oob"),
            i_RXELECIDLEMODE   = 0b00,
            o_RXELECIDLE       = rx_idle,
            i_TXPDELECIDLEMODE = 0b1,
            i_TXELECIDLE       = self.tx_idle
        )
        self.add_lfps(gtx, rx_idle)

        # Timing constraints -----------------------------------------------------------------------
        self.add_timing_constraints(platform, sys_clk, gtx)

# Xilinx Artix7 USB3 Serializer/Deserializer -------------------------------------------------------

class A7USB3SerDes(USB3SerDes):
    """Artix7 GTP USB3 SerDes (Quad PLL, optional RXCDR_CFG override).

    pll: optional external Quad PLL (shared with other protocols in the quad: PCIe, Ethernet, ...),
    with the GTPQuadPLL interface (channel, clk, refclk, lock, reset, config) and configured for
    5Gbps (2.5GHz VCO, D=1). The PLL is then not reset by the transceiver (owned by the user) and
    refclk_pads/refclk_freq are unused.

    tx_clk: optional TX clock shared with another transceiver of the quad on the same PLL (ex: the
    TX clock of Lane 0 for Lane 1 in Gen 1x2: the lanes TX run in lockstep), else the TX clock is
    generated from the transceiver TXOUTCLK.

    rx_idle_min_burst: optional minimum RX non-idle period (s, ex: 40e-9, the shortest LFPS burst):
    shorter non-idle spikes from the RX electrical idle detector are rejected (RXIdleFilter).

    rx_rom_style: 8b/10b checker ROM style ("block" with Yosys/nextpnr-xilinx: RX8b10bChecker).
    """
    def __init__(self, platform, sys_clk, sys_clk_freq, refclk_pads, refclk_freq, tx_pads, rx_pads,
        rxcdr_cfg=None, pll=None, tx_clk=None, rx_idle_min_burst=None, rx_rom_style="distributed"):
        USB3SerDes.__init__(self)

        # # #

        from liteiclink.serdes.gtp_7series import GTPQuadPLL, GTP

        # PLL / Transceiver ------------------------------------------------------------------------
        # Fabric reference clock: PLL from GTGREFCLK (dedicated clock network input). Routing it to
        # GTREFCLK0 goes through general interconnect and the RX quality then depends on the build.
        external_pll = pll is not None
        if not external_pll:
            refclk_from_fabric = isinstance(refclk_pads, (Signal, ClockSignal))
            pll = GTPQuadPLL(self.get_refclk(refclk_pads), refclk_freq, 5e9,
                refclk_from_fabric = refclk_from_fabric)
        self.pll = pll
        gtp = self.add_transceiver("gtp", GTP, pll, tx_pads, rx_pads, sys_clk_freq,
            qpll_reset   = not external_pll,
            tx_clk       = tx_clk,
            rx_rom_style = rx_rom_style)

        # Override GTP RX settings for USB3 --------------------------------------------------------
        # USB3 links have independent clocks and the host uses SSC (0/-5000ppm, 33kHz):
        # - RXCDR_CFG: UG482 Table 4-14 (CDR Recommended Settings for Protocols with SSC,
        #   RXOUT_DIV=1). The 8B/10B (no SSC) settings (Table 4-15, +-1250ppm) saturate the CDR
        #   frequency tracking (recovered clock pinned at ~-1465ppm) and slip a bit every few
        #   hundred bits on hardware.
        # - RXCDR_HOLD_DURING_EIDLE/RXCDR_LOCK_CFG: Xilinx 7-Series PCIe Gen2 GTP wrapper settings
        #   (pcie_7x gt_wrapper): the CDR keeps its frequency during Electrical Idle/LFPS.
        assert pll.config['d'] == 1 # 5Gbps.
        gtp.gtp_params.update(
            p_RX_CM_SEL               = 0b11,   # Programmable, 800mV.
            p_RX_CM_TRIM              = 0b1010,
            p_RXCDR_CFG               = 0x0_0000_87FE_2060_2448_1010 if rxcdr_cfg is None else rxcdr_cfg,
            p_RXCDR_HOLD_DURING_EIDLE = 0b1,
            p_RXCDR_LOCK_CFG          = 0b010101,
            p_RXLPM_INCM_CFG          = 0b0,
            p_RXLPM_IPCM_CFG          = 0b1,
        )

        # Override GTP TX termination for USB3 (800 mV Term Voltage) -------------------------------
        gtp.gtp_params.update(
            i_TXDIFFCTRL = 0b1100,
        )

        # Override GTP parameters/signals to allow LFPS --------------------------------------------
        rx_idle = Signal()
        gtp.gtp_params.update(
            p_PCS_RSVD_ATTR    = 0x000000000100,
            p_RXOOB_CLK_CFG    = "FABRIC",
            i_SIGVALIDCLK      = ClockSignal("oob"),
            p_RXOOB_CFG        = 0b0000110,
            i_RXELECIDLEMODE   = 0b00,
            o_RXELECIDLE       = rx_idle,
            i_TXPDELECIDLEMODE = 0b1,
            i_TXELECIDLE       = self.tx_idle
        )
        rx_idle_burst_cycles = 1
        if rx_idle_min_burst is not None:
            rx_idle_burst_cycles = max(1, int(rx_idle_min_burst*sys_clk_freq))
        self.add_lfps(gtp, rx_idle, rx_idle_burst_cycles=rx_idle_burst_cycles)

        # RX status (debug: comma realignment, elastic buffer), synchronized to sys ----------------
        rx_realign       = Signal()
        rx_bufstatus     = Signal(3)
        self.rx_realign  = Signal()
        self.rx_buferror = Signal()
        gtp.gtp_params.update(
            o_RXBYTEREALIGN = rx_realign,
            o_RXBUFSTATUS   = rx_bufstatus,
        )
        realign_ps  = PulseSynchronizer("rx", "sys")
        buferror_ps = PulseSynchronizer("rx", "sys")
        self.submodules += realign_ps, buferror_ps
        self.comb += [
            realign_ps.i.eq(rx_realign),
            buferror_ps.i.eq(rx_bufstatus[2]),
            self.rx_realign.eq(realign_ps.o),
            self.rx_buferror.eq(buferror_ps.o),
        ]

        # Timing constraints -----------------------------------------------------------------------
        self.add_timing_constraints(platform, sys_clk, gtp, with_tx=tx_clk is None)

# Xilinx UltraScale+ USB3 Serializer/Deserializer --------------------------------------------------

class USPUSB3SerDes(USB3SerDes):
    """UltraScale+ GTY USB3 SerDes (reference clock from dedicated pads or from the fabric).

    gen2_capable: QPLL at 10Gbps, 40-bit transceiver data (4 symbols per cycle), Gen 1 (5Gbps) with
    the /2 TX/RX rate (125MHz transceiver clocks), 10Gbps selected with `rate_10g` (Gen 2, raw
    128b/132b blocks: transceiver raw symbols). Else CPLL at 5Gbps, 20-bit (250MHz).
    """
    def __init__(self, platform, sys_clk, sys_clk_freq, refclk_pads, refclk_freq, tx_pads, rx_pads,
        gen2_capable=False):
        USB3SerDes.__init__(self)
        self.gen2_capable = gen2_capable

        # # #

        from liteiclink.serdes.gty_ultrascale import GTYChannelPLL, GTYQuadPLL, GTY

        # PLL / Transceiver ------------------------------------------------------------------------
        refclk_from_fabric = isinstance(refclk_pads, (Signal, ClockSignal))
        refclk = self.get_refclk(refclk_pads, buffer="IBUFDS_GTE4")
        if gen2_capable:
            self.pll = pll = GTYQuadPLL(refclk, refclk_freq, 10e9,
                refclk_from_fabric = refclk_from_fabric)
            gty = self.add_transceiver("gty", GTY, pll, tx_pads, rx_pads, sys_clk_freq,
                data_width = 40)
            # TX/RX rate: /2 (5Gbps, Gen 1) or /1 (10Gbps, Gen 2) from the 10Gbps QPLL.
            self.comb += [
                gty.tx_rate.eq(Mux(self.rate_10g, 0b001, 0b010)),
                gty.rx_rate.eq(Mux(self.rate_10g, 0b001, 0b010)),
            ]
            # RX re-initialization (~1us) on rate changes (CDR/PCS restart at the new rate).
            rate_10g_d = Signal()
            reinit     = Signal(max=int(sys_clk_freq*1e-6) + 1)
            self.sync += [
                rate_10g_d.eq(self.rate_10g),
                If(self.rate_10g != rate_10g_d,
                    reinit.eq(int(sys_clk_freq*1e-6))
                ).Elif(reinit != 0,
                    reinit.eq(reinit - 1)
                )
            ]
            self.comb += self.rx_reinit.eq(reinit != 0)
            # Raw words (Gen 2).
            self.comb += [
                gty.tx_raw_enable.eq(self.gen2_tx_enable),
                gty.tx_raw.eq(self.gen2_tx_data),
                self.gen2_rx_data.eq(gty.rx_raw),
            ]
        else:
            self.pll = pll = GTYChannelPLL(refclk, refclk_freq, 5e9)
            gty = self.add_transceiver("gty", GTY, pll, tx_pads, rx_pads, sys_clk_freq)
        assert pll.config['d'] == 1 # 5Gbps (CPLL) / 10Gbps (QPLL).

        # Fabric reference clock: CPLL from GTGREFCLK (the QPLL is configured by GTYQuadPLL).
        if refclk_from_fabric and not gen2_capable:
            gty.gty_params.update(
                i_GTREFCLK0     = 0,
                i_GTGREFCLK     = refclk,
                i_CPLLREFCLKSEL = 0b111,
            )

        # Override GTY RX settings for USB3 --------------------------------------------------------
        # USB3 links have independent clocks and the host uses SSC (0/-5000ppm, 33kHz), settings
        # from the Xilinx UltraScale+ Transceivers Wizard (SATA preset at 5Gbps, SSC) and PCIe Gen2
        # (pcie4_uscale_plus) GT wrappers:
        # - RXCDR_CFG2/3: SSC tolerant CDR settings.
        # - RX_SUM_*/RX_DEGEN_CTRL/RX_DFE_AGC_CFG1: 5Gbps settings (LiteICLink: high line rates
        #   ones).
        # - RX/TX_CLK25_DIV: from the reference clock (also clocks the OOB detector).
        # - RXCDRHOLD: the CDR keeps its state during Electrical Idle/LFPS (as pcie4_uscale_plus).
        # - LPM mode (as PCIe Gen1/Gen2, LiteICLink default).
        clk25_div = int((refclk_freq + 25e6 - 1)//25e6)
        rx_idle   = Signal()
        gty.gty_params.update(
            p_RXCDR_CFG2                = 0x0263,
            p_RXCDR_CFG2_GEN2           = 0x263,
            p_RXCDR_CFG3                = 0x001a,
            p_RXCDR_CFG3_GEN2           = 0b011010,
            p_RX_SUM_VCMTUNE            = 0b0011,
            p_RX_SUM_DEGEN_AVTT_OVERITE = 0b0,
            p_RX_DEGEN_CTRL             = 0b100,
            p_RX_DFE_AGC_CFG1           = 0b010,
            p_RX_CLK25_DIV              = clk25_div,
            p_TX_CLK25_DIV              = clk25_div,
            i_RXCDRHOLD                 = rx_idle,
        )

        # Override GTY parameters/signals for USB3 LFPS --------------------------------------------
        gty.gty_params.update(
            p_OOB_PWRUP        = 0b1,
            p_OOBDIVCTL        = 0b01,
            p_RXOOB_CFG        = 0b000000110,
            p_RXOOB_CLK_CFG    = "PMA",
            i_RXELECIDLEMODE   = 0b00,
            o_RXELECIDLE       = rx_idle,
            i_TXPDELECIDLEMODE = 0b1,
            i_TXELECIDLE       = self.tx_idle
        )
        self.add_lfps(gty, rx_idle)

        # Timing constraints -----------------------------------------------------------------------
        self.add_timing_constraints(platform, sys_clk, gty)

# Gowin GW5AST USB3 Serializer/Deserializer --------------------------------------------------------

class GW5RateSequencer(LiteXModule):
    """GTR12 lane rate change (5Gbps <-> 10Gbps): on a rate_10g change, the lane is held in reset
    (busy), the rate dependent registers are written through UPAR (writes: [(addr, value_5g,
    value_10g)] or [(addr, value_5g, value_10g, wait_cycles)]: wait after the write, ex: PLL
    recalibration), then the lane is released after a settling delay. rate_10g is resynchronized
    (asynchronous input). Values: constants or Signals (runtime values, ex: TX FFE)."""
    def __init__(self, upar, writes, settle_cycles=256):
        writes = [tuple(w) + (0,)*(4 - len(w)) for w in writes]
        self.rate_10g = Signal() # i: Asynchronous.
        self.busy     = Signal() # o: Lane held in reset.

        # # #

        rate_10g = Signal()
        current  = Signal()
        self.specials += MultiReg(self.rate_10g, rate_10g)

        index = Signal(max=max(len(writes), 2))
        timer = Signal(max=max([settle_cycles] + [w for a, v5, v10, w in writes]) + 1)
        value = lambda v: C(v, 32) if isinstance(v, int) else v
        self.comb += [
            upar.addr.eq(Array([C(a, 24) for a, v5, v10, w in writes])[index]),
            upar.wrdata.eq(Mux(current,
                Array([value(v10) for a, v5, v10, w in writes])[index],
                Array([value(v5)  for a, v5, v10, w in writes])[index])),
        ]
        waits = [w for a, v5, v10, w in writes]
        self.fsm = fsm = FSM(reset_state="IDLE")
        fsm.act("IDLE",
            If(rate_10g != current,
                NextValue(current, rate_10g),
                NextValue(index, 0),
                NextValue(timer, settle_cycles),
                NextState("RESET")
            )
        )
        fsm.act("RESET",
            # Lane in reset before the registers writes.
            self.busy.eq(1),
            NextValue(timer, timer - 1),
            If(timer == 0, NextState("WRITE"))
        )
        fsm.act("WRITE",
            self.busy.eq(1),
            upar.we.eq(1),
            If(upar.done,
                NextValue(index, index + 1),
                If(index == (len(writes) - 1),
                    NextValue(timer, settle_cycles),
                    NextState("SETTLE")
                ).Elif(Array([C(w > 0) for w in waits])[index],
                    NextValue(timer, Array([C(max(w - 1, 0), len(timer)) for w in waits])[index]),
                    NextState("WAIT")
                )
            )
        )
        fsm.act("WAIT",
            self.busy.eq(1),
            NextValue(timer, timer - 1),
            If(timer == 0, NextState("WRITE"))
        )
        fsm.act("SETTLE",
            self.busy.eq(1),
            NextValue(timer, timer - 1),
            If(timer == 0, NextState("IDLE"))
        )

class GW5UPARPort:
    """UPAR user requests (addr/wrdata/we, done) of a GW5RateSequencer/GW5TXElectricalIdle."""
    def __init__(self):
        self.addr   = Signal(24)
        self.wrdata = Signal(32)
        self.we     = Signal()
        self.done   = Signal()

class GW5UPARArbiter(LiteXModule):
    """UPAR user requests (GW5UPARPort list) to a GTR12UPAR (addr/wrdata/we, done): a request (we
    held until done) is granted to one port until its done, the lowest port first."""
    def __init__(self, ports, upar):
        n     = len(ports)
        grant = Signal(max=max(n, 2))
        busy  = Signal()

        # # #

        select = If(ports[n - 1].we, grant.eq(n - 1), busy.eq(1))
        for i in reversed(range(n - 1)):
            select = If(ports[i].we, grant.eq(i), busy.eq(1)).Else(select)
        self.sync += If(~busy, select).Elif(upar.done, busy.eq(0))
        cases = {}
        for i, port in enumerate(ports):
            cases[i] = [
                upar.addr.eq(port.addr),
                upar.wrdata.eq(port.wrdata),
                upar.we.eq(busy & port.we),
            ]
            self.comb += port.done.eq(busy & (grant == i) & upar.done)
        self.comb += Case(grant, cases)

def gw5_gtr12_share_quad(owner, gtr12, lane, tx_clk=None):
    """GTR12 lane (gtr12, LiteICLink GTR12) instantiated in the quad of another one (owner): its lane
    ports added to the owner's quad instance (its own not instantiated), the quad outputs (QPLLs
    locks, reference clocks detection) taken from the owner. tx_clk: TX fabric clock of the lane
    (ex: the owner's TX clock), else its own TX fabric clock output."""
    prefixes = [f"LN{lane}_", f"LANE{lane}_"]
    for k, v in gtr12.gtr12_params.items():
        if any(p in k for p in prefixes) and not isinstance(v, Constant):
            owner.gtr12_params[k] = v
    gtr12.do_finalize = lambda: None
    # Lane CPLL lock from the owner's instance into its own signal: plls_lock then has a single
    # (combinatorial) driver, not a mix of instance output and assignment (invalid Verilog).
    cpll_lock = Signal()
    owner.gtr12_params[f"o_FABRIC_LANE{lane}_CMU_OK_O"] = cpll_lock
    gtr12.comb += [
        gtr12.plls_lock.eq(Cat(owner.plls_lock[:2], cpll_lock)),
        gtr12.refclk_det.eq(owner.refclk_det),
    ]
    if tx_clk is not None:
        del owner.gtr12_params[f"o_LANE{lane}_PCS_TX_O_FABRIC_CLK"]
        owner.gtr12_params[f"i_LANE{lane}_FABRIC_TX_CLK"] = tx_clk
        # Alias of tx_clk: not kept, so that synthesis merges it into tx_clk (both kept: the merged
        # net can take the alias name and lose tx_clk's timing constraint).
        gtr12.cd_tx.clk.attr.discard(("syn_keep", 1))
        gtr12.comb += gtr12.cd_tx.clk.eq(tx_clk)

class GW5TXElectricalIdle(LiteXModule):
    """GTR12 lane TX Electrical Idle: the TX driver control register (addr) is written with
    idle_value/active_value through UPAR on each change of idle (asynchronous input), the last
    requested value written again when changed during a write, and on refresh (ex: after a lane
    reconfiguration that reset the register)."""
    def __init__(self, upar, addr, idle_value, active_value):
        self.idle    = Signal() # i: Asynchronous.
        self.refresh = Signal() # i: Write the current value again (pulse).

        # # #

        idle    = Signal(reset=1)
        written = Signal()
        current = Signal()
        self.specials += MultiReg(self.idle, idle, reset=1)
        self.comb += [
            upar.addr.eq(addr),
            upar.wrdata.eq(Mux(current, idle_value, active_value)),
        ]
        # The register is written at start (written != idle at reset).
        self.fsm = fsm = FSM(reset_state="IDLE")
        refresh = Signal()
        self.sync += If(self.refresh, refresh.eq(1)).Elif(fsm.ongoing("WRITE"), refresh.eq(0))
        fsm.act("IDLE",
            If((idle != written) | refresh,
                NextValue(current, idle),
                NextState("WRITE")
            )
        )
        fsm.act("WRITE",
            upar.we.eq(1),
            If(upar.done,
                NextValue(written, current),
                NextState("IDLE")
            )
        )

class GW5USB3SerDes(USB3SerDes):
    """Gowin GW5AST-138B/GW5AT-15 GTR12 USB3 SerDes (GW5AST-138B: Q1 lane 0/1, SFP0/SFP1 of the Tang
    Mega 138K Pro dock, 100 MHz REFCLK1 or 125 MHz REFCLK0; GW5AT-15: Q0 lane 0, 125 MHz REFCLK0,
    single quad devices).

    5Gbps, raw 20-bit PMA with 40-bit fabric words (125MHz, 4 symbols per cycle), 8b/10b and
    polarity in the fabric (LiteICLink GTR12), comma alignment by the PCS. The register
    configuration is generated from usb3_pipe/gw5 TOML files with Gowin's tools.

    gen2_capable: 10Gbps selected with `rate_10g` (Gen 2, GW5AST-138B Q1 lanes): the rate dependent
    registers (CDR, QPLL1 output divider, TX lanes clock tree, TX/RX gear FIFOs: 1:2 -> 1:4) are
    written through UPAR with the lane held in reset (GW5RateSequencer), 80-bit raw words at 125MHz
    (Gen 2 raw 128b/132b blocks), same fabric clocks at both rates.

    TX Electrical Idle: lane TX driver control register written through UPAR (GW5TXElectricalIdle),
    LFPS square wave in the raw TX words while idle (bursts made by the driver control).
    rx_idle_source: RX Electrical Idle indicator of the lane ("~astat5": analog status bit 5
    inverted, set while a signal is detected (LFPS bursts toggle it, measured on hardware),
    "elecidle": RXELECIDLE, "[~]astat<n>"), with_upar: SerDes registers runtime access (required),
    upar_clk: UPAR (and quad AHB) clock, xcvr_cd: clock domain of the GTR12 control logic
    (xcvr_clk_freq: its frequency, default sys_clk_freq)
    (free-running, see the Tang Mega 138K Pro target: SerDes datapath on the GTR12 TX clock), pll:
    lane PLL of the register configuration (default: QPLL1 on the GW5AST-138B, QPLL0 on the GW5AT-15
    as Gowin's USB 3.0 PHY IP).
    """
    def __init__(self, platform, sys_clk, sys_clk_freq, lane=0, rx_idle_source="~astat5",
        with_upar=True, upar_clk=None, xcvr_cd="sys", refclk="100M", csr_config=None, tx_cdc=True,
        position=None, pll=None, gen2_capable=False, xcvr_clk_freq=None, quad_owner=None, tx_clk=None):
        USB3SerDes.__init__(self)
        assert with_upar # TX Electrical Idle through UPAR.
        # quad_owner: GW5USB3SerDes owning the quad (GTR12 instance, register configuration, UPAR) of
        # this lane (Gen 1x2: two lanes of a quad), tx_clk: TX fabric clock of this lane (ex: the TX
        # clock of the quad owner lane: lanes TX in lockstep), else its own.
        assert (quad_owner is None) or (not gen2_capable)
        assert (tx_clk is None) or (quad_owner is not None)
        self.xcvr_cd    = xcvr_cd
        self.upar_ports = [] # UPAR users of the quad (GW5UPARPort), arbitrated (quad owner).
        self.gen2_capable = gen2_capable
        if gen2_capable:
            self.gen2_data_width = 80
            self.gen2_tx_data    = Signal(80) # i: Raw TX words (tx clock domain, bit 0 first).
            self.gen2_rx_data    = Signal(80) # o: Raw RX words (rx clock domain, bit 0 first).

        # # #

        from liteiclink.serdes.gtr12_gw5 import GTR12, gtr12_primitives
        from usb3_pipe.gw5 import gw5_usb3_csr_config, gw5_usb3_rate_writes
        from usb3_pipe.gw5 import gw5_tx_idle_reg, GW5_TX_IDLE_VALUE, GW5_TX_ACTIVE_VALUE
        from usb3_pipe.gw5 import GW5_TX_LEVEL_REG, GW5_TX_LEVEL_DEFAULT, GW5_TX_CURSORS_REG
        from usb3_pipe.gw5 import GW5_TX_CURSORS_DEFAULT, GW5_TX_FFE_MANUAL_REG
        from usb3_pipe.gw5 import GW5_TX_FFE_MANUAL_VALUE, GW5_RX_CTLE_BOOST_REG, GW5_RX_CTLE_ATT_REG

        # Quad position: Q0 on single quad devices (GW5AT-15), Q1 on the GW5AST-138B.
        if position is None:
            quad, _  = gtr12_primitives(platform.devicename)
            position = "Q0" if quad == "GTR12_QUADB" else "Q1"
        if pll is None:
            pll = "QPLL0" if position == "Q0" else "QPLL1"
        assert (not gen2_capable) or (position == "Q1") # 10G rate writes: Q1 lanes.

        # Transceiver ------------------------------------------------------------------------------
        if quad_owner is not None:
            csr_config = "" # Quad owner's configuration.
        if csr_config is None:
            csr_config = gw5_usb3_csr_config(lane, "5G", refclk, position=position, pll=pll)
        tcl_commands = len(platform.toolchain.additional_tcl_commands)
        gtr12 = GTR12(platform,
            line_rate   = 5e9,
            csr_config  = csr_config,
            data_width  = 40,
            raw_width   = 80 if gen2_capable else 40,
            position    = position,
            lane        = lane,
            pll         = pll,
            tx_polarity = self.tx_polarity,
            rx_polarity = self.rx_polarity,
            csr_name    = f"usb3_5g_ln{lane}.csr",
            with_upar   = with_upar and (quad_owner is None),
            upar_clk    = upar_clk)
        if quad_owner is not None:
            # Lane of the quad owner's GTR12 instance (no configuration file/UPAR of its own).
            del platform.toolchain.additional_tcl_commands[tcl_commands:]
            gw5_gtr12_share_quad(quad_owner.gtr12, gtr12, lane, tx_clk=tx_clk)
        # GTR12 control logic (PLL lock resynchronization, resets, UPAR) in xcvr_cd: a free-running
        # clock domain when this SerDes "sys" clock domain is renamed to the GTR12 TX clock.
        if xcvr_cd != "sys":
            gtr12 = ClockDomainsRenamer({"sys": xcvr_cd})(gtr12)
        # No RX running disparity check (RX paths at 125MHz on the GW5A fabric), TX datapath input
        # register (PIPE TX multiplexers at 125MHz on the GW5A fabric).
        self.add_xcvr_datapath("gtr12", gtr12, data_width=40, rx_disparity_check=False,
            tx_cdc=tx_cdc, tx_input_register=True)

        # TX Electrical Idle (UPAR writes of the lane TX driver control register): no TX Electrical
        # Idle from the fabric data (constant words: DC level on the AC coupled link, seen on
        # hardware as LFPS bursts lengthened/merged by the link partner, LBPMs not decoded).
        idle_port = GW5UPARPort()
        self.tx_electrical_idle = tx_electrical_idle = ClockDomainsRenamer({"sys": xcvr_cd})(
            GW5TXElectricalIdle(idle_port, gw5_tx_idle_reg(lane, position), GW5_TX_IDLE_VALUE,
                GW5_TX_ACTIVE_VALUE))
        self.comb += tx_electrical_idle.idle.eq(self.tx_idle & ~self.tx_lfps)

        # Gen 2: rate changes (UPAR registers writes, lane held in reset), raw words ---------------
        if gen2_capable:
            rate_port = GW5UPARPort()
            writes = gw5_usb3_rate_writes(lane, refclk, pll=pll,
                clk_freq=sys_clk_freq if xcvr_clk_freq is None else xcvr_clk_freq)
            # TX FFE at 10Gbps (runtime, bring-up: applied at the next rate change, lane 0
            # registers): tx_ffe_manual: amplitude (txlev), post-cursor (c1) and pre-cursor (cm)
            # values, else the configuration defaults (5G values, as read on hardware).
            self.tx_ffe_manual = Signal()  # i
            self.tx_ffe_txlev  = Signal(4) # i
            self.tx_ffe_c1     = Signal(4) # i
            self.tx_ffe_cm     = Signal(4) # i
            if lane == 0:
                txlev = Signal(32)
                c1cm  = Signal(32)
                ffe   = Signal(32)
                self.comb += [
                    txlev.eq(Mux(self.tx_ffe_manual, Cat(C(0, 12), self.tx_ffe_txlev),
                        GW5_TX_LEVEL_DEFAULT)),
                    c1cm.eq(Mux(self.tx_ffe_manual,
                        Cat(self.tx_ffe_cm, C(0, 4), self.tx_ffe_c1),
                        GW5_TX_CURSORS_DEFAULT)),
                    ffe.eq(Mux(self.tx_ffe_manual, GW5_TX_FFE_MANUAL_VALUE, 0)),
                ]
                writes = writes[:1] + [
                    (GW5_TX_LEVEL_REG,      GW5_TX_LEVEL_DEFAULT,   txlev),
                    (GW5_TX_CURSORS_REG,    GW5_TX_CURSORS_DEFAULT, c1cm),
                    (GW5_TX_FFE_MANUAL_REG, 0,                      ffe),
                ] + writes[1:]
            # RX CTLE at 10Gbps (runtime, bring-up: applied at the next rate change, lane 0
            # registers): rx_eq_manual: attenuation (att) and boost values, else the configuration
            # values (gw5_usb3_rate_writes).
            self.rx_eq_manual = Signal()  # i
            self.rx_eq_att    = Signal(4) # i
            self.rx_eq_boost  = Signal(4) # i
            if lane == 0:
                def eq_value(default, value):
                    v = Signal(32)
                    self.comb += v.eq(Mux(self.rx_eq_manual,
                        Cat(C(1, 4), Replicate(value, 4), C(0, 12)), default))
                    return v
                rx_eq = {GW5_RX_CTLE_ATT_REG: self.rx_eq_att, GW5_RX_CTLE_BOOST_REG: self.rx_eq_boost}
                writes = [(w[0], w[1], eq_value(w[2], rx_eq[w[0]]) if w[0] in rx_eq else w[2]) +
                    tuple(w[3:]) for w in writes]
            self.rate_sequencer = rate_sequencer = ClockDomainsRenamer({"sys": xcvr_cd})(
                GW5RateSequencer(rate_port, writes))
            # TX driver control register reset by the lane reconfiguration: written again after.
            busy_d = Signal()
            sync   = getattr(self.sync, xcvr_cd)
            sync  += busy_d.eq(rate_sequencer.busy)
            self.comb += tx_electrical_idle.refresh.eq(busy_d & ~rate_sequencer.busy)
            # TX re-initialization request (bring-up: TX PCS reset without a lane reconfiguration).
            self.tx_reinit_req = Signal() # i
            self.comb += [
                rate_sequencer.rate_10g.eq(self.rate_10g),
                self.tx_reinit.eq(rate_sequencer.busy | self.tx_reinit_req),
                self.rx_reinit.eq(rate_sequencer.busy),
                self.gen2_rx_data.eq(gtr12.rx_raw),
            ]
            # UPAR user requests: rate sequencer while busy (its writes start after the lane reset
            # delay: a TX Electrical Idle write in progress ends before, rewritten if cut).
            ports = [(rate_sequencer.busy, rate_port), (~rate_sequencer.busy, idle_port)]
        else:
            ports = [(1, idle_port)]
        upar_port = GW5UPARPort()
        for sel, port in ports:
            self.comb += [
                If(sel,
                    upar_port.addr.eq(port.addr),
                    upar_port.wrdata.eq(port.wrdata),
                    upar_port.we.eq(port.we),
                ),
                port.done.eq(sel & upar_port.done),
            ]
        # UPAR user of the quad (the quad owner's UPAR, arbitrated between its lanes: do_finalize).
        (self if quad_owner is None else quad_owner).upar_ports.append(upar_port)

        # LFPS -------------------------------------------------------------------------------------
        rx_idle = Signal()
        if rx_idle_source == "elecidle":
            self.comb += rx_idle.eq(gtr12.rx_elecidle)
        else:
            invert = rx_idle_source.startswith("~")
            source = rx_idle_source.lstrip("~")
            assert source.startswith("astat")
            bit = gtr12.astat[int(source[5:])]
            self.comb += rx_idle.eq(~bit if invert else bit)
        # RX words not delivered (GTR12 RX interface FIFO RX_VLD_OUT low for rx_stall_cycles
        # consecutive rx cycles) counted as RX errors: the fabric then decodes the last word again
        # (valid 8b/10b symbols), a Warm Reset LFPS was otherwise received without any decode error
        # and never detected (Tang Mega 138K Pro, RX_VLD_OUT low during the LFPS bursts).
        rx_stall_cycles = 64
        rx_stall_count  = Signal(max=rx_stall_cycles + 1)
        self.rx_stall   = rx_stall = Signal() # o (rx clock domain).
        self.sync.rx += If(gtr12.rx_valid,
            rx_stall_count.eq(0)
        ).Elif(rx_stall_count != rx_stall_cycles,
            rx_stall_count.eq(rx_stall_count + 1)
        )
        self.comb += rx_stall.eq(rx_stall_count == rx_stall_cycles)
        self.add_lfps(gtr12, rx_idle, rx_errors_extra=rx_stall)
        # TX LFPS: bit-level square wave with a 24ns period (41.7MHz, Table 6-29: 20-80ns for
        # SuperSpeedPlus) through the raw TX words whenever the transmitter is idle, the bursts made
        # by the TX Electrical Idle register (the square wave is already running when the driver is
        # enabled and still running when disabled: same UPAR write latency on both burst edges).
        # Measured on hardware (SFP2USB, xHCI Gen 2 host): Polling LFPS/SCDs with the PIPE LFPS
        # pattern (constant words: 48ns period) not received, received with 20-28ns periods.
        self.add_gw5_lfps_tx(gtr12, raw_width=80 if gen2_capable else 40)

        # Timing constraints -----------------------------------------------------------------------
        if tx_clk is None:
            self.add_timing_constraints(platform, sys_clk, gtr12)
        else:
            # TX on the given clock (constrained by its owner).
            platform.add_period_constraint(gtr12.cd_rx.clk, 1e9/gtr12.rx_clk_freq)
            platform.add_false_path_constraints(sys_clk, gtr12.cd_rx.clk)

    def do_finalize(self):
        # UPAR users of the quad (this lane, the lanes sharing the quad) to the quad UPAR.
        if not self.upar_ports:
            return
        upar = self.gtr12.upar
        if len(self.upar_ports) == 1:
            port = self.upar_ports[0]
            self.comb += [
                upar.addr.eq(port.addr),
                upar.wrdata.eq(port.wrdata),
                upar.we.eq(port.we),
                port.done.eq(upar.done),
            ]
        else:
            self.upar_arbiter = ClockDomainsRenamer({"sys": self.xcvr_cd})(
                GW5UPARArbiter(self.upar_ports, upar))

    def add_gw5_lfps_tx(self, gtr12, raw_width, half_period=12e-9):
        """LFPS square wave as raw TX words while idle or in LFPS bursts (tx clock domain):
        half_period in bits at 5Gbps (40-bit words) or 10Gbps (80-bit words, rate_10g)."""
        def lfps_words(bit_rate, word_bits):
            half   = int(half_period*bit_rate)
            period = 2*half
            n      = 1
            while (word_bits*n) % period:
                n += 1
            bits = [int((i % period) < half) for i in range(word_bits*n)]
            return [sum(b << j for j, b in enumerate(bits[word_bits*k:word_bits*(k + 1)]))
                for k in range(n)]
        words_5g = lfps_words(5e9, 40)
        words    = [words_5g]
        if raw_width == 80:
            words_10g = lfps_words(10e9, 80)
            assert len(words_10g) == len(words_5g)
            words.append(words_10g)

        lfps_tx   = Signal()
        rate_10g  = Signal()
        index     = Signal(max=len(words_5g))
        lfps_word = Signal(raw_width)
        self.specials += [
            MultiReg(self.tx_lfps | self.tx_idle, lfps_tx, "tx"),
            MultiReg(self.rate_10g, rate_10g, "tx"),
        ]
        self.sync.tx += [
            If(index == len(words_5g) - 1,
                index.eq(0)
            ).Else(
                index.eq(index + 1)
            ),
            lfps_word.eq(Array(Constant(w, raw_width) for w in words_5g)[index]),
        ]
        if raw_width == 80:
            self.sync.tx += If(rate_10g,
                lfps_word.eq(Array(Constant(w, raw_width) for w in words[1])[index])
            )
        self.comb += [
            gtr12.tx_raw_enable.eq(lfps_tx | self.gen2_tx_enable),
            gtr12.tx_raw.eq(Mux(lfps_tx, lfps_word, self.gen2_tx_data if raw_width == 80 else 0)),
        ]

# Xilinx UltraScale+ GTH USB3 Serializer/Deserializer (GT Wizard hard 8b/10b IP) ---------------------

GTH_HARD8B10B_IP_NAME = "gth_usb3_hard8b10b"

class GTHHard8b10bDecoder:
    """Pre-decoded hard 8b/10b decoder status flags (RXErrorSubstitution/RXErrorMonitor/debug)."""
    predecoded = True

    def __init__(self, name):
        self.invalid         = Signal(name=f"{name}_invalid")
        self.disparity_error = Signal(name=f"{name}_disparity_error")

class GTHTXControl(LiteXModule):
    """Transfer electrical idle, LFPS bypass and level together (USB 3.2 section 6.9).

    Both clocks are nominally 125 MHz. LFPS changes level only every few words. Queue
    transitions so a small clock offset cannot accumulate over a long burst. After a
    TX restart discard stale transitions and resend the current mode.

    The GT keeps TXELECIDLE and the words in step (TXPDELECIDLEMODE = 0), but does not transmit the
    first 3 words after an electrical idle (AMD simulation model). Electrical idle therefore ends lead
    words before a burst. It begins right after it.
    """
    def __init__(self, lead=3):
        assert lead > 0
        self.ready   = Signal()        # sys
        self.idle    = Signal()        # sys
        self.bypass  = Signal()        # sys
        self.level   = Signal()        # sys
        self.idle_tx = Signal(reset=1) # tx
        self.raw_tx  = Signal()        # tx
        self.bit_tx  = Signal()        # tx

        # # #

        self.events = events = stream.ClockDomainCrossing(
            [("mode", 3)], cd_from="sys", cd_to="tx", depth=8,
            with_common_rst=True, with_rst_gating=True)
        request = Cat(self.idle, self.bypass, self.level)
        initial = Signal(reset=1)
        self.sync += If(~self.ready,
            initial.eq(1),
            events.sink.valid.eq(0),
        ).Elif(~events.sink.valid | events.sink.ready,
            events.sink.valid.eq(initial | (events.sink.mode != request)),
            events.sink.mode.eq(request),
            initial.eq(0),
        )
        self.comb += events.source.ready.eq(1)

        # Modes delayed by lead words, except the end of the electrical idle.
        modes = [Signal(3, reset=0b001) for _ in range(lead + 1)]
        self.sync.tx += If(events.source.valid, modes[0].eq(events.source.mode))
        self.sync.tx += [delayed.eq(mode) for mode, delayed in zip(modes, modes[1:])]
        self.sync.tx += [
            Cat(self.raw_tx, self.bit_tx).eq(modes[-1][1:]),
            self.idle_tx.eq(Reduce("AND", [mode[0] for mode in modes])),
        ]

class GTHRXDetect(LiteXModule):
    """GTHE4 receiver detection sequence (UG576 "TX Receiver Detect Support", USB 3.2 6.11).

    The transmitter enters P1 (TXPD=2), TXDETECTRX starts the detection, and RXSTATUS is valid in the
    cycle where PHYSTATUS is high (3: receiver present, 0: absent). The receiver stays in P0: its
    recovered clock samples PHYSTATUS/RXSTATUS. The transmitter must be in electrical idle.

    UG576 only describes this for PCI Express designs. AMD's simulation model also answers with
    PCS_PCIE_EN = FALSE, in P1 only: PHYSTATUS 0.4 us after TXDETECTRX, and 1.2 us after each power
    state change. A ZCU104 with an open connector answers too (absent, 400 of 400 detections). If
    PHYSTATUS never comes, the detection ends after timeout_time with present = 0 and timed_out = 1.
    """
    def __init__(self, sys_clk_freq, power_time=16e-6, timeout_time=100e-6):
        # sys.
        self.ready     = Signal() # i: TX/RX resets done and user clocks active.
        self.request   = Signal() # i: Held until done.
        self.done      = Signal() # o: Pulse.
        self.present   = Signal() # o: Result of the last detection.
        self.timed_out = Signal() # o: No PHYSTATUS in the last detection.
        # tx.
        self.txpd       = Signal(2)
        self.txdetectrx = Signal()
        # rx.
        self.phystatus = Signal()
        self.rxstatus  = Signal(3)

        # # #

        power_down = Signal()
        detect     = Signal()
        self.power_timer   = power_timer   = WaitTimer(int(power_time*sys_clk_freq))
        self.timeout_timer = timeout_timer = WaitTimer(int(timeout_time*sys_clk_freq))

        # Only TXPD[1] changes (P0 <-> P1).
        power_down_r = Signal()
        detect_r     = Signal()
        self.sync += [power_down_r.eq(power_down), detect_r.eq(detect)]
        self.specials += [
            MultiReg(power_down_r, self.txpd[1],     "tx"),
            MultiReg(detect_r,     self.txdetectrx, "tx"),
        ]

        # First PHYSTATUS of the detection. The power state changes can also pulse PHYSTATUS: ignored
        # out of the detection.
        detect_rx  = Signal()
        seen_rx    = Signal()
        present_rx = Signal()
        seen       = Signal()
        present    = Signal()
        self.specials += MultiReg(detect_r, detect_rx, "rx")
        self.sync.rx += If(~detect_rx,
            seen_rx.eq(0),
        ).Elif(self.phystatus & ~seen_rx,
            seen_rx.eq(1),
            present_rx.eq(self.rxstatus == 0b011),
        )
        self.specials += [
            MultiReg(seen_rx,    seen),
            MultiReg(present_rx, present),
        ]
        seen_d = Signal() # present is stable one cycle after seen.
        self.sync += seen_d.eq(seen)

        self.fsm = fsm = FSM(reset_state="IDLE")
        fsm.act("IDLE",
            If(self.request & self.ready,
                NextState("POWER-DOWN")
            )
        )
        fsm.act("POWER-DOWN",
            power_down.eq(1),
            power_timer.wait.eq(self.ready), # Also after a RX re-initialization in progress.
            If(power_timer.done & ~seen,
                NextState("DETECT")
            )
        )
        fsm.act("DETECT",
            power_down.eq(1),
            detect.eq(1),
            timeout_timer.wait.eq(1),
            If(seen & seen_d,
                NextValue(self.present,   present),
                NextValue(self.timed_out, 0),
                NextState("RELEASE")
            ).Elif(timeout_timer.done,
                NextValue(self.present,   0),
                NextValue(self.timed_out, 1),
                NextState("RELEASE")
            )
        )
        fsm.act("RELEASE",
            # TXDETECTRX released in P1.
            power_down.eq(1),
            If(~seen | ~self.ready,
                NextState("POWER-UP")
            )
        )
        fsm.act("POWER-UP",
            power_timer.wait.eq(1),
            If(power_timer.done,
                NextState("DONE")
            )
        )
        fsm.act("DONE",
            self.done.eq(1),
            NextState("IDLE")
        )

class GTH4Hard8b10b(LiteXModule):
    """GTHE4 wrapper around a generated GT Wizard hard 8b/10b IP.

    IP configuration: 5Gbps, 125MHz CPLL reference, 32-bit user / 40-bit internal hard 8b/10b,
    125MHz user clocks, RX elastic buffer, OOB enabled, CPLL calibration/powergood helpers included.
    The generated IP module name must be `ip_name` and its XCI added to the platform.

    with_lfps_ports: bring-up of the GTHE4 LFPS detectors (RXLFPS*DET, not described in UG576), with
    an IP generated with these optional ports (GTH_LFPS_PORTS=1). rx_lfps_det is in sys: Warm Reset
    (0), U2/Loopback exit (1), U3 wakeup (2). The TX LFPS generators of the primitive stay off.

    with_raw_rx: rx_raw (sys) disables the hard 8b/10b decoder, rx_raw_data (rx) is then the raw
    40-bit words, first received bit in bit 0 (UG576 RX interface). source is not usable meanwhile.
    rx_raw_active is rx_raw in the rx clock domain (to be used there: a single synchronizer).

    with_rx_detect: receiver detection sequencer (rx_detector, GTHRXDetect).

    with_line_detector: LFPS and data found in the raw words (line_detector, RXLineDetector). The hard
    decoder is then always off and the words are decoded in the fabric, so that LFPS and data are
    seen at any time. line_control (RXLineControl) holds the clock recovery without data (RXCDRHOLD:
    lock to reference) and resets the receiver from its PMA on when it may have followed noise
    (RXPMARESET: rx_ready stays set, the rx clock stops for a few us). It looks for data when rx_align
    is set: in all the LTSSM states in which the partner starts to send Training Sequences.
    """
    def __init__(self, sys_clk, sys_clk_freq, refclk, tx_pads, rx_pads,
        ip_name = GTH_HARD8B10B_IP_NAME, with_lfps_ports=False, with_raw_rx=False,
        with_rx_detect=False, with_line_detector=False):
        assert sys_clk_freq == 125e6

        # SerDes interface (USB3SerDes.add_xcvr_datapath).
        self.sink   = stream.Endpoint([("data", 32), ("ctrl", 4)])
        self.source = stream.Endpoint([("data", 32), ("ctrl", 4)])
        self.cd_tx  = ClockDomain()
        self.cd_rx  = ClockDomain()
        self.tx_clk_freq = 125e6
        self.rx_clk_freq = 125e6
        self.tx_enable  = Signal(reset=1)
        self.rx_enable  = Signal(reset=1)
        self.tx_ready   = Signal()
        self.rx_ready   = Signal()
        self.rx_align   = Signal(reset=1)
        self.tx_idle    = Signal()
        self.rx_idle    = Signal()
        self.tx_inhibit = Signal()
        self.loopback   = Signal(3)
        self.tx_polarity = Signal()
        self.rx_polarity = Signal()
        self.tx_produce_pattern = Signal()
        self.tx_pattern = Signal(40)
        self.rx_cdrhold  = Signal()
        if with_line_detector:
            self.decoders = [ClockDomainsRenamer("rx")(Decoder(lsb_first=True)) for _ in range(4)]
            self.submodules += self.decoders
        else:
            self.decoders = [GTHHard8b10bDecoder(f"gth_decoder{i}") for i in range(4)]

        # Clock-active and reset-done handshake flags below are sampled in sys.
        # Other IP outputs are raw and must be synchronized before sys use.
        self.cplllock     = Signal()
        self.gtpowergood  = Signal()
        self.tx_done      = Signal()
        self.rx_done      = Signal()
        self.tx_active    = Signal()
        self.rx_active    = Signal()
        self.rx_bufstatus = Signal(3)
        self.rx_cdrlock   = Signal()
        self.rx_resetdone = Signal()
        self.tx_resetdone = Signal()

        # DRP interface (DRPControl/USB3SerDesDebug; internal IP arbiter handles CPLL calibration).
        self.drp     = DRPInterface(address_width=10)
        self.drp_mux = DRPMux(address_width=10)
        self.drp_mux.add_interface(self.drp)

        # # #

        # IP clocks/reset/status.
        tx_usrclk2  = Signal()
        rx_usrclk2  = Signal()

        reset_all      = Signal()
        reset_rx_dp    = Signal()
        userclk_reset  = Signal()
        tx_done_raw    = Signal()
        rx_done_raw    = Signal()
        tx_active_raw  = Signal()
        rx_active_raw  = Signal()
        tx_inactive_sys = Signal(reset=1)
        rx_inactive_sys = Signal(reset=1)
        self.comb += userclk_reset.eq(~self.gtpowergood)
        # Registers: the resets of the IP are asynchronous and the enables decode LTSSM state bits. A
        # glitch of the decoder on a state change (Rx.Detect.Quiet to Rx.Detect.Active) reset the
        # receiver on hardware: 7.4ms without receiver at each receiver detection.
        self.sync += [
            reset_all.eq(~self.tx_enable),
            reset_rx_dp.eq(~self.rx_enable),
        ]
        # The Wizard already synchronizes its clock-active flags internally.
        # Require two live user-clock edges before accepting each indication.
        # Loss of active asynchronously sets the qualifier even with the user
        # clock stopped. The datapath reset depends on ready, so keep it out of
        # this handshake. Use the reset synchronizer output directly.
        self.cd_tx_status = ClockDomain()
        self.cd_rx_status = ClockDomain()
        self.comb += [
            self.cd_tx_status.clk.eq(tx_usrclk2),
            self.cd_rx_status.clk.eq(rx_usrclk2),
        ]
        self.specials += [
            AsyncResetSynchronizer(self.cd_tx_status, ~tx_active_raw),
            AsyncResetSynchronizer(self.cd_rx_status, ~rx_active_raw),
        ]
        # Synchronize before combining flags. Register the async reset request.
        self.specials += [
            MultiReg(tx_done_raw,   self.tx_done),
            MultiReg(rx_done_raw,   self.rx_done),
            MultiReg(self.cd_tx_status.rst, tx_inactive_sys, reset=1),
            MultiReg(self.cd_rx_status.rst, rx_inactive_sys, reset=1),
        ]
        self.comb += [
            self.tx_active.eq(~tx_inactive_sys),
            self.rx_active.eq(~rx_inactive_sys),
        ]
        self.sync += [
            self.tx_ready.eq(self.tx_done & self.tx_active),
            self.rx_ready.eq(self.rx_done & self.rx_active),
        ]
        self.comb += [
            self.cd_tx.clk.eq(tx_usrclk2),
            self.cd_rx.clk.eq(rx_usrclk2),
        ]
        self.specials += [
            AsyncResetSynchronizer(self.cd_tx, ~self.tx_ready),
            AsyncResetSynchronizer(self.cd_rx, ~self.rx_ready),
        ]

        # TX/RX user data + hard 8b/10b control/K sidebands.
        rx_userdata = Signal(32)
        rxctrl0     = Signal(16)
        rxctrl1     = Signal(16)
        rxctrl2     = Signal(8)
        rxctrl3     = Signal(8)
        txdata      = Signal(32)
        txctrl0     = Signal(16)
        txctrl1     = Signal(16)
        txctrl2     = Signal(8)
        txbypass    = Signal(8)
        self.tx_control = control = GTHTXControl()
        self.comb += [
            control.ready.eq(self.tx_ready),
            control.idle.eq(self.tx_idle),
            control.bypass.eq(self.tx_produce_pattern),
            control.level.eq(self.tx_pattern[0]),
        ]
        # The GT samples these controls on its own user clocks.
        tx_polarity = Signal()
        tx_inhibit  = Signal()
        rx_polarity = Signal()
        rx_align    = Signal()
        # Both enables can decode multiple LTSSM state bits. Keep that
        # combinational logic on the source side of a sys register.
        inhibit_sys = Signal()
        align_sys   = Signal(reset=1)
        self.sync += [
            inhibit_sys.eq(self.tx_inhibit),
            align_sys.eq(self.rx_align),
        ]
        self.specials += [
            MultiReg(self.tx_polarity, tx_polarity, "tx"),
            MultiReg(inhibit_sys,      tx_inhibit,  "tx"),
            MultiReg(self.rx_polarity, rx_polarity, "rx"),
            MultiReg(align_sys,        rx_align,    "rx", reset=1),
        ]
        pat = control.bit_tx
        self.comb += [
            self.sink.ready.eq(1),
            self.source.valid.eq(1),
            # Normal data / LFPS: per-byte 8b10b bypass with all-0/all-1 symbols.
            txdata.eq(Mux(control.raw_tx,
                Replicate(pat, 32), self.sink.data)),
            txctrl2.eq(Mux(control.raw_tx,
                Constant(0, 8), Cat(self.sink.ctrl, Constant(0, 4)))),
            txctrl0.eq(Mux(control.raw_tx,
                Cat(Replicate(pat, 4), Constant(0, 12)), Constant(0, 16))),
            txctrl1.eq(Mux(control.raw_tx,
                Cat(Replicate(pat, 4), Constant(0, 12)), Constant(0, 16))),
            txbypass.eq(Mux(control.raw_tx, 0x0f, 0)),
        ]
        # Received symbols: raw (decoder off) or decoded by the hard decoder.
        if with_raw_rx or with_line_detector:
            self.rx_raw_data = Signal(40)
            self.comb += self.rx_raw_data.eq(Cat(*[
                Cat(rx_userdata[8*i:8*(i+1)], rxctrl0[i], rxctrl1[i]) for i in range(4)]))
        for i, decoder in enumerate(self.decoders):
            if with_line_detector:
                self.comb += [
                    decoder.input.eq(self.rx_raw_data[10*i:10*(i+1)]),
                    self.source.data[8*i:8*(i+1)].eq(decoder.d),
                    self.source.ctrl[i].eq(decoder.k),
                ]
            else:
                self.comb += [
                    decoder.invalid.eq(rxctrl3[i]),
                    decoder.disparity_error.eq(rxctrl1[i] & ~rxctrl3[i]),
                    self.source.data[8*i:8*(i+1)].eq(rx_userdata[8*i:8*(i+1)]),
                    self.source.ctrl[i].eq(rxctrl0[i]),
                ]

        # GTHE4 LFPS detectors. Their clock domain and pulse width are not documented: each output
        # sets its flag asynchronously, released on sys, so that a short pulse is not missed.
        lfps_ports = {}
        if with_lfps_ports:
            self.rx_lfps_det = Signal(3)
            for i, name in enumerate(["rxlfpstresetdet", "rxlfpsu2lpexitdet", "rxlfpsu3wakedet"]):
                det = Signal(name=name)
                cd  = ClockDomain(f"rx_lfps_det{i}")
                setattr(self, f"cd_rx_lfps_det{i}", cd)
                self.comb     += cd.clk.eq(ClockSignal("sys"))
                self.specials += [
                    AsyncResetSynchronizer(cd, det),
                    MultiReg(cd.rst, self.rx_lfps_det[i]),
                ]
                lfps_ports[f"o_{name}_out"] = det
            for name in ["txlfpstreset", "txlfpsu2lpexit", "txlfpsu3wake"]:
                lfps_ports[f"i_{name}_in"] = 0

        rx_decode = 1
        if with_raw_rx:
            self.rx_raw        = Signal()
            self.rx_raw_active = Signal()
            rx_decode = Signal(reset=1)
            self.specials += MultiReg(self.rx_raw, self.rx_raw_active, "rx")
            self.comb += rx_decode.eq(~self.rx_raw_active)

        # LFPS/data detection. Clock recovery held with the receiver in reset.
        rx_cdrhold, rx_pmareset = self.rx_cdrhold, 0
        if with_line_detector:
            self.line_detector = line_detector = ClockDomainsRenamer("rx")(RXLineDetector())
            self.line_control  = line_control  = RXLineControl(line_detector.lfps, line_detector.data)
            rx_decode   = 0
            rx_cdrhold  = Signal()
            rx_pmareset = line_control.pma_reset
            self.comb += [
                line_detector.raw.eq(self.rx_raw_data),
                line_control.restart.eq(~self.rx_ready),
                line_control.expect_data.eq(self.rx_align),
                rx_cdrhold.eq(self.rx_cdrhold | line_control.hold),
            ]

        # Receiver detection.
        txpd, txdetectrx = 0b00, 0
        rx_detect_ports  = {}
        if with_rx_detect:
            self.rx_detector = rx_detector = GTHRXDetect(sys_clk_freq)
            self.comb += rx_detector.ready.eq(self.tx_ready & self.rx_ready)
            txpd, txdetectrx = rx_detector.txpd, rx_detector.txdetectrx
            rx_detect_ports  = dict(
                o_phystatus_out = rx_detector.phystatus,
                o_rxstatus_out  = rx_detector.rxstatus,
            )

        # Generated GT Wizard hard-8b10b IP.
        self.specials += Instance(ip_name,
            **lfps_ports,
            **rx_detect_ports,
            # User clocks / reset controller.
            i_gtwiz_userclk_tx_reset_in       = userclk_reset,
            i_gtwiz_userclk_rx_reset_in       = userclk_reset,
            o_gtwiz_userclk_tx_usrclk2_out    = tx_usrclk2,
            o_gtwiz_userclk_rx_usrclk2_out    = rx_usrclk2,
            o_gtwiz_userclk_tx_active_out     = tx_active_raw,
            o_gtwiz_userclk_rx_active_out     = rx_active_raw,
            i_gtwiz_reset_clk_freerun_in      = sys_clk,
            i_gtwiz_reset_all_in              = reset_all,
            i_gtwiz_reset_tx_pll_and_datapath_in = 0,
            i_gtwiz_reset_tx_datapath_in      = 0,
            i_gtwiz_reset_rx_pll_and_datapath_in = 0,
            i_gtwiz_reset_rx_datapath_in      = reset_rx_dp,
            o_gtwiz_reset_tx_done_out         = tx_done_raw,
            o_gtwiz_reset_rx_done_out         = rx_done_raw,
            # User data. 8b10b hard encoder/decoder enabled.
            i_gtwiz_userdata_tx_in            = txdata,
            o_gtwiz_userdata_rx_out           = rx_userdata,
            # DRP.
            i_drpaddr_in                      = self.drp_mux.addr,
            i_drpclk_in                       = sys_clk,
            i_drpdi_in                        = self.drp_mux.di,
            i_drpen_in                        = self.drp_mux.en,
            i_drpwe_in                        = self.drp_mux.we,
            o_drpdo_out                       = self.drp_mux.do,
            o_drprdy_out                      = self.drp_mux.rdy,
            # Transceiver pads / reference clock.
            i_gtrefclk0_in                    = refclk,
            i_gthrxn_in                       = rx_pads.n,
            i_gthrxp_in                       = rx_pads.p,
            o_gthtxn_out                      = tx_pads.n,
            o_gthtxp_out                      = tx_pads.p,
            # Control.
            i_loopback_in                     = self.loopback,
            i_rx8b10ben_in                    = rx_decode,
            i_rxcdrhold_in                    = rx_cdrhold,
            i_rxcommadeten_in                 = 1,
            i_rxelecidlemode_in               = 0b00,
            i_rxmcommaalignen_in              = rx_align,
            i_rxoobreset_in                   = 0,
            i_rxpcommaalignen_in              = rx_align,
            i_rxpmareset_in                   = rx_pmareset,
            i_rxpd_in                         = 0b00,
            i_rxpolarity_in                   = rx_polarity,
            i_rxslide_in                      = 0,
            i_tx8b10bbypass_in                = txbypass,
            i_tx8b10ben_in                    = 1,
            i_txctrl0_in                      = txctrl0,
            i_txctrl1_in                      = txctrl1,
            i_txctrl2_in                      = txctrl2,
            i_txdetectrx_in                   = txdetectrx,
            i_txdiffctrl_in                   = 0b11000,
            i_txelecidle_in                   = control.idle_tx,
            i_txinhibit_in                    = tx_inhibit,
            i_txpd_in                         = txpd,
            i_txpdelecidlemode_in             = 0, # TXELECIDLE/TXPD in step with the words.
            i_txpolarity_in                   = tx_polarity,
            i_txpostcursor_in                 = 0,
            i_txprecursor_in                  = 0,
            # Status / receive controls.
            o_cplllock_out                    = self.cplllock,
            o_gtpowergood_out                 = self.gtpowergood,
            o_rxbufstatus_out                 = self.rx_bufstatus,
            o_rxcdrlock_out                   = self.rx_cdrlock,
            o_rxctrl0_out                     = rxctrl0,
            o_rxctrl1_out                     = rxctrl1,
            o_rxctrl2_out                     = rxctrl2,
            o_rxctrl3_out                     = rxctrl3,
            o_rxelecidle_out                  = self.rx_idle,
            o_rxresetdone_out                 = self.rx_resetdone,
            o_txresetdone_out                 = self.tx_resetdone,
        )

    def add_stream_endpoints(self):
        # Sink/source already exist (decoded 32-bit data + 4-bit ctrl), nothing to do.
        pass

class GTHSelfTest(LiteXModule):
    """Link training without a partner (GTHUSB3SerDes with_self_test).

    With enable set, the own transmit electrical idle replaces the one of the idle detector and each
    receiver detection finds a receiver at once. Without, both pass (rx_idle 3 cycles later). The
    electrical idle part is not used with the line detector, which receives the own LFPS.
    """
    def __init__(self, detector=None):
        self.enable      = Signal()        # i: Change it only with the PHY in reset.
        self.tx_idle     = Signal()        # i
        self.rx_elecidle = Signal(reset=1) # i: Asynchronous.
        self.rx_idle     = Signal(reset=1) # o
        # Receiver detection, as GTHRXDetect.
        self.request = Signal()
        self.done    = Signal()
        self.present = Signal()

        # # #

        rx_elecidle = Signal(reset=1)
        self.specials += MultiReg(self.rx_elecidle, rx_elecidle, reset=1)
        self.sync += self.rx_idle.eq(Mux(self.enable, self.tx_idle, rx_elecidle))
        if detector is not None:
            self.comb += If(self.enable,
                self.done.eq(self.request),
                self.present.eq(1),
            ).Else(
                detector.request.eq(self.request),
                self.done.eq(detector.done),
                self.present.eq(detector.present),
            )

class GTHUSB3SerDes(USB3SerDes):
    """UltraScale+ GTH USB3 SerDes using a GT Wizard hard 8b/10b IP (32-bit user / 40-bit
    internal, 125MHz user clocks). The generated IP module `ip_name` must be added to the
    platform as an IP/XCI and its helper resets/calibration/powergood are handled by the IP.
    refclk_freq: 125MHz (FMC GBTCLK0_M2C) or 156.25MHz (ZCU104 onboard MGTREFCLK1_226); the
    generated IP must be configured for the same reference clock frequency.

    with_self_test: link training without a partner. With self_test set, rx_idle follows the own
    tx_idle and the receiver detection always finds a receiver: the LTSSM then trains with its own
    transmitter, with the data looped in the transceiver (gth.loopback, a near-end loopback carries
    no LFPS for the idle detector) or on the board. The idle detector and the receiver detection are
    not tested.

    with_line_detector: LFPS and data found in the raw received words (RXLineDetector) instead of the
    idle detector of the transceiver: a loopback then also carries the LFPS, and the self test only
    replaces the receiver detection.
    """
    def __init__(self, platform, sys_clk, sys_clk_freq, refclk_pads, refclk_freq,
        tx_pads, rx_pads, ip_name=GTH_HARD8B10B_IP_NAME, with_lfps_ports=False, with_raw_rx=False,
        with_rx_detect=False, with_self_test=False, with_line_detector=False):
        USB3SerDes.__init__(self)
        assert sys_clk_freq == 125e6
        assert refclk_freq in (125e6, 156.25e6)
        self.gen2_capable = False

        # # #

        refclk = self.get_refclk(refclk_pads, buffer="IBUFDS_GTE4")
        gth = GTH4Hard8b10b(sys_clk, sys_clk_freq, refclk, tx_pads, rx_pads, ip_name=ip_name,
            with_lfps_ports=with_lfps_ports, with_raw_rx=with_raw_rx,
            with_rx_detect=with_rx_detect, with_line_detector=with_line_detector)
        rx_idle  = gth.line_control.idle if with_line_detector else gth.rx_idle
        detector = gth.rx_detector if with_rx_detect else None
        if with_self_test:
            self.self_test_control = control = GTHSelfTest(detector)
            self.self_test = control.enable
            if not with_line_detector:
                self.comb += [
                    control.tx_idle.eq(self.tx_idle),
                    control.rx_elecidle.eq(gth.rx_idle),
                ]
                rx_idle = control.rx_idle
            if with_rx_detect:
                detector = control
        if with_rx_detect:
            self.rx_detect_capable = True
            self.comb += [
                detector.request.eq(self.rx_detect),
                self.rx_detect_done.eq(detector.done),
                self.rx_detect_present.eq(detector.present),
            ]
        self.comb += [
            gth.tx_idle.eq(self.tx_idle),
            gth.tx_polarity.eq(self.tx_polarity),
            gth.rx_polarity.eq(self.rx_polarity),
        ]
        self.add_xcvr_datapath("gth", gth, data_width=40)
        self.add_lfps(gth, rx_idle)
        self.add_timing_constraints(platform, sys_clk, gth)

# Lattice ECP5 USB3 Serializer/Deserializer --------------------------------------------------------

class ECP5USB3SerDes(USB3SerDes):
    """Lattice ECP5-5G DCU USB3 SerDes (LiteICLink SerDesECP5: raw 10BSER DCU channel, 40-bit
    125MHz fabric words, fabric 8b/10b/comma alignment).

    refclk/refclk_freq: DCU reference clock (fabric clock: 250MHz x20 for 5Gbps, ex: ECPIX-5, the
    100MHz EXTREF0 input only reaches 2.5Gbps with the x25 multiplier). TX Electrical Idle from the
    DCU FFC_EI_EN input, RX Electrical Idle from the RX loss of signal detector, DCU RX settings for
    USB3 (rx_settings).

    xcvr_cd: clock domain of the DCU control logic (initialization, resets, SCI): a free-running
    clock domain when this SerDes "sys" clock domain is renamed to the DCU TX clock (PIPE on the TX
    clock, LTSSM/Link Layer/Core at a lower frequency: USB3PHY pipe_cd), tx_cdc: TX datapath clock
    domain crossing (no CDC with the SerDes logic on the DCU TX clock).
    """
    # DCU RX settings (over LiteICLink's SerDesECP5 ones), from LUNA's ECP5 SerDes PHY (Great Scott
    # Gadgets, BSD-3-Clause, luna/gateware/interface/serdes_phy/ecp5.py) and the ECPIX-5 bring-up:
    # the CDR/DCO calibration and lock window are the RX fix with the host SSC (host TSEQ word
    # errors 1.4e-1 -> ~1e-4), the equalizer settings are within the run-to-run spread.
    rx_settings = dict(
        p_CHX_RXTERM_CM         = "0b10",  # RX termination to GND (USB3 receiver detection).
        p_CHX_REQ_EN            = "0b1",   # Equalizer enabled.
        p_CHX_REQ_LVL_SET       = "0b00",  # Equalizer attenuation.
        p_CHX_RX_RATE_SEL       = "0d06",  # Equalizer pole position.
        p_CHX_PDEN_SEL          = "0b0",   # CDR phase detector always enabled (not disabled on LOS).
        p_CHX_DCOCALDIV         = "0b010", # DCO calibration.
        p_CHX_DCODISBDAVOID     = "0b1",
        p_CHX_DCONUOFLSB        = "0b101",
        p_CHX_BAND_THRESHOLD    = "0d0",
        p_CHX_CALIB_CK_MODE     = "0b1",
        p_D_DCO_CALIB_TIME_SEL  = "0b00",
        p_D_CDR_LOL_SET         = "0b10",  # +-4000ppm lock, +-7000ppm unlock (SSC).
        p_CHX_RX_LOS_HYST_EN    = "0b0",   # No loss of signal hysteresis.
        i_CHX_FFC_SIGNAL_DETECT = 0,       # DCU word alignment unused (fabric alignment).
        p_CHX_ENABLE_CG_ALIGN   = "0b0",
    )

    def __init__(self, platform, sys_clk, sys_clk_freq, refclk, refclk_freq, tx_pads, rx_pads,
        dual=0, channel=0, xcvr_cd="sys", tx_cdc=True):
        USB3SerDes.__init__(self)

        # # #

        from liteiclink.serdes.serdes_ecp5 import SerDesECP5PLL, SerDesECP5

        # Transceiver ------------------------------------------------------------------------------
        self.pll = pll = SerDesECP5PLL(refclk, refclk_freq, linerate=5e9)
        dcu = SerDesECP5(pll, tx_pads, rx_pads,
            dual        = dual,
            channel     = channel,
            data_width  = 40,
            tx_polarity = self.tx_polarity,
            rx_polarity = self.rx_polarity,
            with_oob    = True) # TX up without RX signal (LFPS), fabric alignment, FFC_EI_EN.
        dcu.serdes_params.update(self.rx_settings)
        if xcvr_cd != "sys":
            dcu = ClockDomainsRenamer({"sys": xcvr_cd})(dcu)
        # No RX running disparity check, TX datapath input register (125MHz on the ECP5 fabric),
        # 8b/10b checker lookups in logic (no 1024 entries distributed RAM on ECP5).
        self.add_xcvr_datapath("dcu", dcu, data_width=40, rx_disparity_check=False,
            tx_cdc=tx_cdc, tx_input_register=True, rx_rom_style="logic")

        # LFPS -------------------------------------------------------------------------------------
        self.add_lfps(dcu, dcu.rx_idle)
        self.comb += dcu.tx_idle.eq(self.tx_idle & ~self.tx_lfps)

        # Timing constraints (DCU clocks at linerate/20, CLKDIVF /2 for the 40-bit words) ----------
        platform.add_period_constraint(dcu.txoutclk, 1e9/(2*dcu.tx_clk_freq))
        platform.add_period_constraint(dcu.rxoutclk, 1e9/(2*dcu.rx_clk_freq))
        platform.add_false_path_constraints(sys_clk, dcu.txoutclk, dcu.rxoutclk)
