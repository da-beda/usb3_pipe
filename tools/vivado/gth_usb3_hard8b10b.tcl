# Generate the GT Wizard hard-8b10b GTHE4 IP used by GTHUSB3SerDes (Option A2).
#
# Run from the usb3_pipe repository root in Vivado 2025.2 (or newer if verified):
#   vivado -mode batch -nojournal -nolog -source tools/vivado/gth_usb3_hard8b10b.tcl
#
# Output project/XCI: build/vivado/gth_usb3_hard8b10b_project/ (override with GTH_PROJECT_NAME)
# Reference clock: 125 MHz (default, FMC GBTCLK0_M2C) or 156.25 MHz (set GTH_REFCLK_FREQ,
# ZCU104 onboard MGTREFCLK1_226 HDMI_DRU_CLOCK).
# LFPS bring-up: GTH_LFPS_PORTS=1 adds the GTHE4 LFPS detector/generator ports (GTHUSB3SerDes
# with_lfps_ports, bench/zcu104.py --lfps-ports).
# The target adds the generated XCI with platform.add_ip(...).

set root [file normalize [file join [file dirname [file normalize [info script]]] ../..]]
set refclk_freq 125
if {[info exists ::env(GTH_REFCLK_FREQ)]} {
    set refclk_freq $::env(GTH_REFCLK_FREQ)
}
set projname gth_usb3_hard8b10b_project
if {[info exists ::env(GTH_PROJECT_NAME)]} {
    set projname $::env(GTH_PROJECT_NAME)
}
set projdir [file join $root build vivado $projname]
set ipname gth_usb3_hard8b10b
set clk25_div [expr {int(ceil(double($refclk_freq)/25.0))}]
file delete -force $projdir
create_project -force $ipname $projdir -part xczu7ev-ffvc1156-2-e

# Optional ports required by GTH4Hard8b10b (DRP, OOB/electrical idle, comma, controls/status).
set optional_ports {drpclk_in drpaddr_in drpdi_in drpen_in drpwe_in drpdo_out drprdy_out \
  rxpd_in txpd_in rxpolarity_in txpolarity_in loopback_in \
  txdiffctrl_in txprecursor_in txpostcursor_in \
  txelecidle_in txpdelecidlemode_in txdetectrx_in txinhibit_in \
  rxelecidlemode_in rxcdrhold_in rxpmareset_in rxoobreset_in rxelecidle_out \
  rxcommadeten_in rxmcommaalignen_in rxpcommaalignen_in \
  rxbufstatus_out rxclkcorcnt_out \
  rxcdrlock_out rxresetdone_out txresetdone_out rxrecclkout_out \
  cplllock_out phystatus_out rxstatus_out tx8b10bbypass_in \
  rxcominitdet_out rxcomsasdet_out rxcomwakedet_out}

set lfps_ports [expr {[info exists ::env(GTH_LFPS_PORTS)] && $::env(GTH_LFPS_PORTS) eq "1"}]
if {$lfps_ports} {
    lappend optional_ports txlfpstreset_in txlfpsu2lpexit_in txlfpsu3wake_in \
      rxlfpstresetdet_out rxlfpsu2lpexitdet_out rxlfpsu3wakedet_out
}

if {$refclk_freq == 125} {
    set tx_outclk_source {TXPLLREFCLK_DIV1}
} else {
    set tx_outclk_source {TXOUTCLKPCS}
}
set cfg [list \
  CONFIG.CHANNEL_ENABLE {X0Y15} \
  CONFIG.GT_DIRECTION {BOTH} \
  CONFIG.GT_TYPE {GTH} \
  CONFIG.PRESET {GTH-SATA} \
  CONFIG.LOCATE_COMMON {CORE} \
  CONFIG.LOCATE_IN_SYSTEM_IBERT_CORE {NONE} \
  CONFIG.LOCATE_RESET_CONTROLLER {CORE} \
  CONFIG.LOCATE_RX_BUFFER_BYPASS_CONTROLLER {CORE} \
  CONFIG.LOCATE_RX_USER_CLOCKING {CORE} \
  CONFIG.LOCATE_TX_BUFFER_BYPASS_CONTROLLER {CORE} \
  CONFIG.LOCATE_TX_USER_CLOCKING {CORE} \
  CONFIG.LOCATE_USER_DATA_WIDTH_SIZING {CORE} \
  CONFIG.ENABLE_OPTIONAL_PORTS $optional_ports \
  CONFIG.TX_LINE_RATE {5} \
  CONFIG.RX_LINE_RATE {5} \
  CONFIG.TX_REFCLK_FREQUENCY $refclk_freq \
  CONFIG.RX_REFCLK_FREQUENCY $refclk_freq \
  CONFIG.TX_PLL_TYPE {CPLL} \
  CONFIG.RX_PLL_TYPE {CPLL} \
  CONFIG.TX_DATA_ENCODING {8B10B} \
  CONFIG.RX_DATA_DECODING {8B10B} \
  CONFIG.TX_USER_DATA_WIDTH {32} \
  CONFIG.RX_USER_DATA_WIDTH {32} \
  CONFIG.TX_INT_DATA_WIDTH {40} \
  CONFIG.RX_INT_DATA_WIDTH {40} \
  CONFIG.TX_BUFFER_MODE {1} \
  CONFIG.RX_BUFFER_MODE {1} \
  CONFIG.RX_BUFFER_BYPASS_MODE {MULTI} \
  CONFIG.TX_OUTCLK_SOURCE $tx_outclk_source \
  CONFIG.RX_OUTCLK_SOURCE {RXOUTCLKPMA} \
  CONFIG.RX_PPM_OFFSET {700} \
  CONFIG.RX_SSC_PPM {5000} \
  CONFIG.INS_LOSS_NYQ {6} \
  CONFIG.RX_EQ_MODE {LPM} \
  CONFIG.RX_COUPLING {AC} \
  CONFIG.RX_TERMINATION {PROGRAMMABLE} \
  CONFIG.RX_TERMINATION_PROG_VALUE {800} \
  CONFIG.RX_COMMA_ALIGN_WORD {1} \
  CONFIG.RX_COMMA_P_ENABLE {true} \
  CONFIG.RX_COMMA_M_ENABLE {true} \
  CONFIG.OOB_ENABLE {true} \
  CONFIG.USB_ENABLE {false} \
  CONFIG.INCLUDE_CPLL_CAL {2} \
  CONFIG.USER_GTPOWERGOOD_DELAY_EN {1} \
  CONFIG.SIM_CPLL_CAL_BYPASS {1} \
  CONFIG.FREERUN_FREQUENCY {125} \
]

create_ip -name gtwizard_ultrascale -vendor xilinx.com -library ip -module_name $ipname
set ip [get_ips $ipname]
set_property -dict $cfg $ip
if {[catch {generate_target all $ip} err]} {
    puts "GTH_IP_GENERATE_FAILED $err"
    exit 1
}

# Guard the hard-8b10b/OOB configuration expected by GTH4Hard8b10b.
set wrapper [file join $projdir ${ipname}.gen sources_1 ip $ipname synth ${ipname}_gthe4_channel_wrapper.v]
set fh [open $wrapper r]
set text [read $fh]
close $fh
foreach {label pattern} {
    OOB_PWRUP         {.GTHE4_CHANNEL_OOB_PWRUP                      (1'b1)}
    OOBDIVCTL         {.GTHE4_CHANNEL_OOBDIVCTL                      (2'b01)}
    RXELECIDLEMODE    {.GTHE4_CHANNEL_RXELECIDLEMODE_VAL             (2'b00)}
    RX_DATA_WIDTH     {.GTHE4_CHANNEL_RX_DATA_WIDTH                  (40)}
    TX_DATA_WIDTH     {.GTHE4_CHANNEL_TX_DATA_WIDTH                  (40)}
    RX_INT_DATAWIDTH  {.GTHE4_CHANNEL_RX_INT_DATAWIDTH               (1)}
    TX_INT_DATAWIDTH  {.GTHE4_CHANNEL_TX_INT_DATAWIDTH               (1)}
    RX8B10BEN         {.GTHE4_CHANNEL_RX8B10BEN_VAL                  (1'b1)}
    TX8B10BEN         {.GTHE4_CHANNEL_TX8B10BEN_VAL                  (1'b1)}
    TXDIFFCTRL        {.GTHE4_CHANNEL_TXDIFFCTRL_VAL                 (5'b11000)}
    ALIGN_COMMA_WORD  {.GTHE4_CHANNEL_ALIGN_COMMA_WORD               (1)}
} {
    if {![string match "*$pattern*" $text]} {
        puts "GTH_IP_ATTR_FAILED $label missing: $pattern"
        exit 1
    }
}
foreach label {RX_CLK25_DIV TX_CLK25_DIV} {
    set pattern ".GTHE4_CHANNEL_${label}                   ($clk25_div)"
    if {![string match "*$pattern*" $text]} {
        puts "GTH_IP_ATTR_FAILED $label missing: $pattern"
        exit 1
    }
}
if {$lfps_ports} {
    set fh [open [file join $projdir ${ipname}.gen sources_1 ip $ipname synth ${ipname}.v] r]
    set top [read $fh]
    close $fh
    foreach port {txlfpstreset_in txlfpsu2lpexit_in txlfpsu3wake_in \
      rxlfpstresetdet_out rxlfpsu2lpexitdet_out rxlfpsu3wakedet_out} {
        if {[string first " $port;" $top] < 0} {
            puts "GTH_IP_PORT_FAILED $port"
            exit 1
        }
    }
}
puts "GTH_IP_GENERATED $projdir"
puts "GTH_IP_XCI [file join $projdir ${ipname}.srcs sources_1 ip $ipname ${ipname}.xci]"
puts "GTH_IP_DONE"
