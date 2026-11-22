// MCL86 microcode ROM: 4096 x 32, one registered read port.
//
// eu.v instantiates "EU4Kx32" (a Xilinx block-RAM core upstream); this replaces it with an
// inferred ROM so Quartus maps it to M4K blocks. Bit 31 is never set in Version 4 microcode, so
// Quartus drops it and the ROM takes 31 M4Ks, not 32.
//
// The init file path is relative to the Quartus project directory (quartus/<proj>/). Simulations
// run from elsewhere override it with +define+MCL86_UCODE_HEX="...".
`ifndef MCL86_UCODE_HEX
`define MCL86_UCODE_HEX "../../rtl/mcl86/ucode_oc.hex"
`endif

module EU4Kx32 (
    input  wire        clka,
    input  wire [11:0] addra,
    output reg  [31:0] douta
);
    reg [31:0] rom [0:4095];

    initial $readmemh(`MCL86_UCODE_HEX, rom);

    always @(posedge clka)
        douta <= rom[addra];
endmodule
