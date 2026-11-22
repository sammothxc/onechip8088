// PS/2 scan code set 2 (what the OneChipBook's keyboard MCU sends) -> set 1 (what the XT PPI,
// the BIOS and ELKS's kbd-scancode driver expect): the 8042's translation, done here.
//
//   F0 xx   -> set1(xx) | 80h (break)       E0 and E1 prefixes pass through unchanged
//   codes with no set-1 meaning (the MCU's Fn key sends 00; AA self-test, FA ack, ...) are dropped
// Output goes through an 8-byte FIFO (one key can be 4 bytes, e.g. E0 F0 xx -> E0 yy+80h), drained
// whenever the PPI's latch is free. The table is generated from host/ocb.py's SET2 names.
module kbd_xlat (
    input  wire       clk,
    input  wire       rst,
    input  wire       in_valid,         // raw set-2 byte from ps2_rx
    input  wire [7:0] in_data,
    output wire       out_valid,
    output wire [7:0] out_data,
    input  wire       out_ready
);
    function [7:0] s1;                  // 00 = no translation
        input [7:0] c;
        case (c)
            8'h01: s1 = 8'h43;
            8'h03: s1 = 8'h3F;
            8'h04: s1 = 8'h3D;
            8'h05: s1 = 8'h3B;
            8'h06: s1 = 8'h3C;
            8'h07: s1 = 8'h58;
            8'h09: s1 = 8'h44;
            8'h0A: s1 = 8'h42;
            8'h0B: s1 = 8'h40;
            8'h0C: s1 = 8'h3E;
            8'h0D: s1 = 8'h0F;
            8'h0E: s1 = 8'h29;
            8'h11: s1 = 8'h38;
            8'h12: s1 = 8'h2A;
            8'h14: s1 = 8'h1D;
            8'h15: s1 = 8'h10;
            8'h16: s1 = 8'h02;
            8'h1A: s1 = 8'h2C;
            8'h1B: s1 = 8'h1F;
            8'h1C: s1 = 8'h1E;
            8'h1D: s1 = 8'h11;
            8'h1E: s1 = 8'h03;
            8'h1F: s1 = 8'h5B;
            8'h21: s1 = 8'h2E;
            8'h22: s1 = 8'h2D;
            8'h23: s1 = 8'h20;
            8'h24: s1 = 8'h12;
            8'h25: s1 = 8'h05;
            8'h26: s1 = 8'h04;
            8'h27: s1 = 8'h5C;
            8'h29: s1 = 8'h39;
            8'h2A: s1 = 8'h2F;
            8'h2B: s1 = 8'h21;
            8'h2C: s1 = 8'h14;
            8'h2D: s1 = 8'h13;
            8'h2E: s1 = 8'h06;
            8'h2F: s1 = 8'h5D;
            8'h31: s1 = 8'h31;
            8'h32: s1 = 8'h30;
            8'h33: s1 = 8'h23;
            8'h34: s1 = 8'h22;
            8'h35: s1 = 8'h15;
            8'h36: s1 = 8'h07;
            8'h3A: s1 = 8'h32;
            8'h3B: s1 = 8'h24;
            8'h3C: s1 = 8'h16;
            8'h3D: s1 = 8'h08;
            8'h3E: s1 = 8'h09;
            8'h41: s1 = 8'h33;
            8'h42: s1 = 8'h25;
            8'h43: s1 = 8'h17;
            8'h44: s1 = 8'h18;
            8'h45: s1 = 8'h0B;
            8'h46: s1 = 8'h0A;
            8'h49: s1 = 8'h34;
            8'h4A: s1 = 8'h35;
            8'h4B: s1 = 8'h26;
            8'h4C: s1 = 8'h27;
            8'h4D: s1 = 8'h19;
            8'h4E: s1 = 8'h0C;
            8'h52: s1 = 8'h28;
            8'h54: s1 = 8'h1A;
            8'h55: s1 = 8'h0D;
            8'h58: s1 = 8'h3A;
            8'h59: s1 = 8'h36;
            8'h5A: s1 = 8'h1C;
            8'h5B: s1 = 8'h1B;
            8'h5D: s1 = 8'h2B;
            8'h66: s1 = 8'h0E;
            8'h69: s1 = 8'h4F;
            8'h6B: s1 = 8'h4B;
            8'h6C: s1 = 8'h47;
            8'h70: s1 = 8'h52;
            8'h71: s1 = 8'h53;
            8'h72: s1 = 8'h50;
            8'h73: s1 = 8'h4C;
            8'h74: s1 = 8'h4D;
            8'h75: s1 = 8'h48;
            8'h76: s1 = 8'h01;
            8'h77: s1 = 8'h45;
            8'h78: s1 = 8'h57;
            8'h79: s1 = 8'h4E;
            8'h7A: s1 = 8'h51;
            8'h7B: s1 = 8'h4A;
            8'h7C: s1 = 8'h37;
            8'h7D: s1 = 8'h49;
            8'h7E: s1 = 8'h46;
            8'h83: s1 = 8'h41;
            default: s1 = 8'h00;
        endcase
    endfunction

    reg       brk;
    (* ramstyle = "logic" *) reg [7:0] q [0:7];
    reg [2:0] qw, qr;
    reg [3:0] qn;

    wire [7:0] t    = s1(in_data);
    wire       pfx  = (in_data == 8'hE0) || (in_data == 8'hE1);
    wire       push = in_valid && in_data != 8'hF0 && (pfx || t != 8'h00) && qn != 4'd8;
    wire [7:0] pval = pfx ? in_data : (t | {brk, 7'd0});
    wire       pop  = out_valid && out_ready;

    assign out_valid = (qn != 4'd0);
    assign out_data  = q[qr];

    always @(posedge clk) begin
        if (rst) begin
            brk <= 1'b0; qw <= 3'd0; qr <= 3'd0; qn <= 4'd0;
        end else begin
            if (in_valid) begin
                if (in_data == 8'hF0)
                    brk <= 1'b1;
                else if (!pfx)
                    brk <= 1'b0;                 // break flag survives an E0 prefix
            end
            if (push) begin
                q[qw] <= pval;
                qw <= qw + 3'd1;
            end
            if (pop)
                qr <= qr + 3'd1;
            case ({push, pop})
                2'b10: qn <= qn + 4'd1;
                2'b01: qn <= qn - 4'd1;
                default: ;
            endcase
        end
    end
endmodule
