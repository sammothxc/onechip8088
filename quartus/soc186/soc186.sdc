create_clock -name clk_21m -period 46.561 [get_ports {clk_21m}]
derive_pll_clocks
derive_clock_uncertainty

# The SDRAM's clock as it leaves PIN_38 (PLL e0, 180 degrees behind the system clock).
create_generated_clock -name sdram_clk_pin -source [get_pins {pll|altpll_component|pll|extclk[0]}] [get_ports {sdram_clk}]

# K4S561632E-class, CL2: tSS 1.5 ns, tSH 0.8 ns, tAC 6 ns, tOH 2.5 ns; ~0.5 ns of trace.
set sdram_out [get_ports {sdram_a[*] sdram_ba[*] sdram_cs_n sdram_ras_n sdram_cas_n sdram_we_n sdram_ldqm sdram_udqm sdram_dq[*]}]
set_output_delay -clock sdram_clk_pin -max  2.0 $sdram_out
set_output_delay -clock sdram_clk_pin -min -0.8 $sdram_out
set_input_delay  -clock sdram_clk_pin -max  6.5 [get_ports {sdram_dq[*]}]
set_input_delay  -clock sdram_clk_pin -min  2.5 [get_ports {sdram_dq[*]}]

set_false_path -from [get_ports {fnr_n esp_rxd}] -to *
set_false_path -from * -to [get_ports {esp_txd led[*] led9 sdram_cke}]

# System (clk[0], 42.95 MHz) <-> pixel (clk[1], 64.43 MHz): only quasi-static video registers
# cross, through 2-flop synchronizers in cga_text; VRAM is a dual-clock RAM.
set_false_path -from [get_clocks {pll|altpll_component|pll|clk[0]}] -to [get_clocks {pll|altpll_component|pll|clk[1]}]
set_false_path -from [get_clocks {pll|altpll_component|pll|clk[1]}] -to [get_clocks {pll|altpll_component|pll|clk[0]}]
set_false_path -from * -to [get_ports {vga_r[*] vga_g[*] vga_b[*] vga_hs vga_vs dac_l[*] dac_r[*]}]

# SD card: SCLK is a divided, registered signal (<= 10.7 MHz); MISO is sampled a half SCLK
# period after the card changes it. Not worth modelling as a source-synchronous interface.
set_false_path -from [get_ports {sd_miso}] -to *
set_false_path -from * -to [get_ports {sd_clk sd_mosi sd_cs_n}]

# Slow asynchronous inputs, synchronized in the RTL.
set_false_path -from [get_ports {ps2_clk ps2_data dip[*]}] -to *

# Next186 runs on the system clock with CE high at most every other clock (next186_cpu.v):
# its paths, and those between it and the BIU's slow state (the queue, DIN, the current access),
# have two clocks. (Not ph, which toggles every clock and gates CE.)
set n186_core [get_registers {*|next186_cpu:cpu|Next186_CPU:core|*}]
set n186_slow [get_registers {*|next186_cpu:cpu|q* *|next186_cpu:cpu|op_* *|next186_cpu:cpu|din*}]
set_multicycle_path -setup -end 2 -from $n186_core -to [get_registers {*|next186_cpu:cpu|*}]
set_multicycle_path -hold  -end 1 -from $n186_core -to [get_registers {*|next186_cpu:cpu|*}]
set_multicycle_path -setup -end 2 -from $n186_slow -to $n186_core
set_multicycle_path -hold  -end 1 -from $n186_slow -to $n186_core
