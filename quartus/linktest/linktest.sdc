create_clock -name clk_21m -period 46.561 [get_ports {clk_21m}]
derive_pll_clocks
derive_clock_uncertainty

# All board I/O here is asynchronous or slow; the RTL synchronizes what it reads.
set_false_path -from [get_ports {fnr_n}] -to *
set_false_path -from [get_ports {link_io[*]}] -to *
set_false_path -from * -to [get_ports {link_io[*]}]
set_false_path -from * -to [get_ports {led[*] led9}]
