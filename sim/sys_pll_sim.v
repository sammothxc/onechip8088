// Simulation stand-in for rtl/sys_pll.v (no altera_mf needed). The testbench drives clk_21m at
// the system rate itself, so c0 passes it through; e0 is c0 delayed by half a 42.95 MHz period
// (the probe's 180-degree SDRAM clock). c1 is a free-running 64.43 MHz pixel clock (not
// phase-locked to c0; the design treats the two domains as asynchronous anyway).
// Lock is reported after 1 us.
`timescale 1ns/1ps
module sys_pll #(
    parameter MULT        = 3,
    parameter C1_USED     = "PORT_UNUSED",
    parameter C1_MULT     = 3,
    parameter E0_USED     = "PORT_UNUSED",
    parameter E0_PHASE_PS = "0"
) (
    input  wire inclk0,
    output wire c0,
    output wire c1,
    output wire e0,
    output reg  locked
);
    assign c0 = inclk0;
    assign #11.64 e0 = inclk0;
    reg pix = 1'b0;
    always #7.76 pix = ~pix;
    assign c1 = pix;
    initial begin
        locked = 1'b0;
        #1000 locked = 1'b1;
    end
endmodule
