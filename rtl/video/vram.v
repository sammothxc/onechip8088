// Text VRAM: 2048 cells x 16 bits = 4 KB, CGA layout ({attribute, character} per cell).
//
// Port A (system clock): read/write with a byte enable per half. Port B (pixel clock): read only.
//
// For Quartus this is an explicit altsyncram in true dual-port mode (8 M4K). Written as
// inferred RAM, Quartus 11 duplicated it, one copy per read port (16 M4K), which the full SoC
// can't afford. Simulation (SIM defined) uses an equivalent behavioral model.
//
// Power-up contents are a test card (tools/mkvram.py): vram.mif for Quartus, vram_lo/hi.hex for
// simulation. A fresh bitstream shows something with no host attached.
`ifndef VRAM_MIF
`define VRAM_MIF "../../rtl/video/vram.mif"
`endif
`ifndef VRAM_LO_HEX
`define VRAM_LO_HEX "../../rtl/video/vram_lo.hex"
`endif
`ifndef VRAM_HI_HEX
`define VRAM_HI_HEX "../../rtl/video/vram_hi.hex"
`endif

module vram (
    input  wire        clka,
    input  wire [10:0] addra,
    input  wire [15:0] dina,
    input  wire [1:0]  wea,
    output wire [15:0] douta,

    input  wire        clkb,
    input  wire [10:0] addrb,
    output wire [15:0] doutb
);
`ifdef SIM
    reg [7:0]  lo [0:2047];                 // characters
    reg [7:0]  hi [0:2047];                 // attributes
    reg [15:0] qa, qb;
    initial begin
        $readmemh(`VRAM_LO_HEX, lo);
        $readmemh(`VRAM_HI_HEX, hi);
    end
    always @(posedge clka) begin
        if (wea[0]) lo[addra] <= dina[7:0];
        if (wea[1]) hi[addra] <= dina[15:8];
        qa <= {hi[addra], lo[addra]};
    end
    always @(posedge clkb)
        qb <= {hi[addrb], lo[addrb]};
    assign douta = qa;
    assign doutb = qb;
`else
    altsyncram ram (
        .clock0    (clka),
        .address_a (addra),
        .data_a    (dina),
        .wren_a    (|wea),
        .byteena_a (wea),
        .q_a       (douta),
        .clock1    (clkb),
        .address_b (addrb),
        .data_b    (16'h0000),
        .wren_b    (1'b0),
        .q_b       (doutb)
    );
    defparam
        ram.operation_mode                     = "BIDIR_DUAL_PORT",
        ram.intended_device_family             = "Cyclone",
        ram.lpm_type                           = "altsyncram",
        ram.ram_block_type                     = "M4K",
        ram.width_a                            = 16,
        ram.widthad_a                          = 11,
        ram.numwords_a                         = 2048,
        ram.width_b                            = 16,
        ram.widthad_b                          = 11,
        ram.numwords_b                         = 2048,
        ram.width_byteena_a                    = 2,
        ram.byte_size                          = 8,
        ram.outdata_reg_a                      = "UNREGISTERED",
        ram.outdata_reg_b                      = "UNREGISTERED",
        ram.address_reg_b                      = "CLOCK1",
        ram.indata_reg_b                       = "CLOCK1",
        ram.wrcontrol_wraddress_reg_b          = "CLOCK1",
        ram.read_during_write_mode_mixed_ports = "DONT_CARE",
        ram.power_up_uninitialized             = "FALSE",
        ram.init_file                          = `VRAM_MIF;
`endif
endmodule
