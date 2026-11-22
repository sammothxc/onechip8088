// Simulation stand-in for rtl/sys_pll.v (no altera_mf needed). The testbench drives clk_21m at
// the 64.43 MHz system rate, so the "PLL" just passes it through and reports lock after 1 us.
`timescale 1ns/1ps
module sys_pll (
    input  wire inclk0,
    output wire c0,
    output reg  locked
);
    assign c0 = inclk0;
    initial begin
        locked = 1'b0;
        #1000 locked = 1'b1;
    end
endmodule
