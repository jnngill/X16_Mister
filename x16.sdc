# ============================================================================
# x16.sdc -- X16 core timing constraints (applied ON TOP of sys/sys_top.sdc).
#
# sys_top.sdc line 14 cuts the whole core PLL group from the HDMI/audio/system
# clocks, but its `*[*]` wildcard lumps all THREE core outputs into a single
# group, so they are analyzed as synchronous to each other:
#
#   outclk_0  general[0]  25.0 MHz  pix_clk  (VERA VGA)
#   outclk_1  general[1]  12.5 MHz  aud_mclk (IKAOPM)
#   outclk_3  general[3] 100.0 MHz  sdram_clk (SDRAM controller, hps_io)
#
# cpu_clk is divided from sdram_clk in rtl/cpu_clkgen.sv: 8 MHz, or 12.5 or
# 16.7 MHz in Turbo.  It is constrained at the fastest speed.
#
# The cpu_clk <-> pix_clk crossing (VERA external bus) is handled in HARDWARE by
# rtl/vera_bus.sv + per-domain reset synchronizers, so the three
# domains are genuinely asynchronous.  Declare them mutually async -- exactly as
# the working C5G reference (x16_monitor/C5G.sdc) does.  Without this the 8 MHz
# domain shows ~-18 ns worst slack on phantom cpu<->pix paths.
# ============================================================================
# cpu_clk <-> sdram_clk goes through toggle synchronizers (ext_ram_sdram and
# friends), so those two are asynchronous as well.
create_generated_clock -name cpu_clk -divide_by 6 \
    -source [get_pins -compatibility_mode {*|pll|pll_inst|altera_pll_i|general[3].gpll~PLL_OUTPUT_COUNTER|divclk}] \
    [get_registers {emu:emu|cpu_clkgen:u_cpuclk|cpu_clk}]
set_clock_groups -asynchronous -group [get_clocks {cpu_clk}]
set_clock_groups -asynchronous \
    -group [get_clocks {*|pll|pll_inst|altera_pll_i|general[0].gpll~PLL_OUTPUT_COUNTER|divclk}] \
    -group [get_clocks {*|pll|pll_inst|altera_pll_i|general[3].gpll~PLL_OUTPUT_COUNTER|divclk}]
