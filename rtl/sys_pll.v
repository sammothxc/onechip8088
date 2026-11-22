// Clocks from the 21.47727 MHz crystal.
//   c0: x MULT (3 = 64.43181 MHz, 2 = 42.95454 MHz), the system clock.
//   c1: x C1_MULT (the 64.43 MHz pixel clock with C1_MULT = 3). Set C1_USED = "PORT_USED".
//   e0: x MULT on the PLL's dedicated output pin (PIN_38 = SDRAM CLK), shifted by E0_PHASE_PS.
//       Set E0_USED = "PORT_USED" to enable it. Same route as the Apple II core's SDRAM clock.
//
// Hand-copied from the Quartus 11.0 MegaWizard output that already works on this board
// (onechipbook-dev/03-keyboard/vga65mhz_pll.v). The fitter's PLL summary for that build reports
// M=30, N=1 (VCO 644.3 MHz), i.e. exactly x3. Two changes: the module is renamed, and the ratio is
// written as 3/1 instead of the wizard's 64400/21477 so the request is exact.
//
// Simulation uses sim/sys_pll_sim.v instead (no altera_mf library needed).

// synopsys translate_off
`timescale 1 ps / 1 ps
// synopsys translate_on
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
    output wire locked
);
    wire [5:0] clk_out;
    wire [3:0] extclk_out;
    assign c0 = clk_out[0];
    assign c1 = clk_out[1];
    assign e0 = extclk_out[0];

    altpll altpll_component (
        .inclk              ({1'b0, inclk0}),
        .clk                (clk_out),
        .locked             (locked),
        .activeclock        (),
        .areset             (1'b0),
        .clkbad             (),
        .clkena             ({6{1'b1}}),
        .clkloss            (),
        .clkswitch          (1'b0),
        .configupdate       (1'b0),
        .enable0            (),
        .enable1            (),
        .extclk             (extclk_out),
        .extclkena          ({4{1'b1}}),
        .fbin               (1'b1),
        .fbmimicbidir       (),
        .fbout              (),
        .fref               (),
        .icdrclk            (),
        .pfdena             (1'b1),
        .phasecounterselect ({4{1'b1}}),
        .phasedone          (),
        .phasestep          (1'b1),
        .phaseupdown        (1'b1),
        .pllena             (1'b1),
        .scanaclr           (1'b0),
        .scanclk            (1'b0),
        .scanclkena         (1'b1),
        .scandata           (1'b0),
        .scandataout        (),
        .scandone           (),
        .scanread           (1'b0),
        .scanwrite          (1'b0),
        .sclkout0           (),
        .sclkout1           (),
        .vcooverrange       (),
        .vcounderrange      ()
    );
    defparam
        altpll_component.clk0_divide_by          = 1,
        altpll_component.clk0_duty_cycle         = 50,
        altpll_component.clk0_multiply_by        = MULT,
        altpll_component.clk0_phase_shift        = "0",
        altpll_component.clk1_divide_by          = 1,
        altpll_component.clk1_duty_cycle         = 50,
        altpll_component.clk1_multiply_by        = C1_MULT,
        altpll_component.clk1_phase_shift        = "0",
        altpll_component.compensate_clock        = "CLK0",
        altpll_component.extclk0_divide_by       = 1,
        altpll_component.extclk0_duty_cycle      = 50,
        altpll_component.extclk0_multiply_by     = MULT,
        altpll_component.extclk0_phase_shift     = E0_PHASE_PS,
        altpll_component.inclk0_input_frequency  = 46561,
        altpll_component.intended_device_family  = "Cyclone",
        altpll_component.invalid_lock_multiplier = 5,
        altpll_component.lpm_hint                = "CBX_MODULE_PREFIX=sys_pll",
        altpll_component.lpm_type                = "altpll",
        altpll_component.operation_mode          = "NORMAL",
        altpll_component.pll_type                = "AUTO",
        altpll_component.port_activeclock        = "PORT_UNUSED",
        altpll_component.port_areset             = "PORT_UNUSED",
        altpll_component.port_clkbad0            = "PORT_UNUSED",
        altpll_component.port_clkbad1            = "PORT_UNUSED",
        altpll_component.port_clkloss            = "PORT_UNUSED",
        altpll_component.port_clkswitch          = "PORT_UNUSED",
        altpll_component.port_configupdate       = "PORT_UNUSED",
        altpll_component.port_fbin               = "PORT_UNUSED",
        altpll_component.port_inclk0             = "PORT_USED",
        altpll_component.port_inclk1             = "PORT_UNUSED",
        altpll_component.port_locked             = "PORT_USED",
        altpll_component.port_pfdena             = "PORT_UNUSED",
        altpll_component.port_phasecounterselect = "PORT_UNUSED",
        altpll_component.port_phasedone          = "PORT_UNUSED",
        altpll_component.port_phasestep          = "PORT_UNUSED",
        altpll_component.port_phaseupdown        = "PORT_UNUSED",
        altpll_component.port_pllena             = "PORT_UNUSED",
        altpll_component.port_scanaclr           = "PORT_UNUSED",
        altpll_component.port_scanclk            = "PORT_UNUSED",
        altpll_component.port_scanclkena         = "PORT_UNUSED",
        altpll_component.port_scandata           = "PORT_UNUSED",
        altpll_component.port_scandataout        = "PORT_UNUSED",
        altpll_component.port_scandone           = "PORT_UNUSED",
        altpll_component.port_scanread           = "PORT_UNUSED",
        altpll_component.port_scanwrite          = "PORT_UNUSED",
        altpll_component.port_clk0               = "PORT_USED",
        altpll_component.port_clk1               = C1_USED,
        altpll_component.port_clk3               = "PORT_UNUSED",
        altpll_component.port_clk4               = "PORT_UNUSED",
        altpll_component.port_clk5               = "PORT_UNUSED",
        altpll_component.port_clkena0            = "PORT_UNUSED",
        altpll_component.port_clkena1            = "PORT_UNUSED",
        altpll_component.port_clkena3            = "PORT_UNUSED",
        altpll_component.port_clkena4            = "PORT_UNUSED",
        altpll_component.port_clkena5            = "PORT_UNUSED",
        altpll_component.port_extclk0            = E0_USED,
        altpll_component.port_extclk1            = "PORT_UNUSED",
        altpll_component.port_extclk2            = "PORT_UNUSED",
        altpll_component.port_extclk3            = "PORT_UNUSED",
        altpll_component.valid_lock_multiplier   = 1;
endmodule
