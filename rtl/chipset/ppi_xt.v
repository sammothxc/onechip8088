// IBM PC/XT 8255 PPI as the BIOS and ELKS see it (fixed configuration, mode word ignored):
//
//   60h (port A, read)  keyboard scan code (set 1). A new code raises IRQ1 and stays latched
//                       until software pulses port B bit 7.
//   61h (port B, r/w)   bit 0: PIT counter 2 gate   bit 1: speaker data
//                       bit 3: SW1-4 / SW5-8 select for port C (XT)   bit 7: keyboard clear
//                       (bits 2, 4-6 are stored and read back; parity/IO-check NMI is unused)
//   62h (port C, read)  bits 3:0: the half of the configuration switches picked by 61h bit 3
//                       bit 5: PIT counter 2 output   (other bits read 0)
//   63h                 mode register: writes ignored
//
// Configuration switches (XT SW1): bit 0 = floppy drives present, bits 3:2 = RAM banks,
// bits 5:4 = video (10 = 80x25 colour), bits 7:6 = number of floppies - 1.
module ppi_xt #(
    parameter [7:0] SWITCHES = 8'b0010_1100     // no floppies, 4 banks, 80x25 colour
) (
    input  wire       clk,
    input  wire       rst,

    input  wire       cs,               // ports 60h-63h
    input  wire [1:0] a,
    input  wire       wr,
    input  wire [7:0] din,
    output reg  [7:0] dout,

    input  wire       kb_valid,         // a set-1 byte from the keyboard translator
    input  wire [7:0] kb_code,
    output wire       kb_ready,         // latch empty: the translator may send the next byte
    output wire       irq1,

    input  wire       pit2_out,
    output wire       pit2_gate,
    output wire       spk_data
);
    reg [7:0] portb;
    reg [7:0] code;
    reg       full;

    assign pit2_gate = portb[0];
    assign spk_data  = portb[1];
    assign irq1      = full;
    assign kb_ready  = !full && !portb[7];

    always @(posedge clk) begin
        if (rst) begin
            portb <= 8'h00;
            code  <= 8'h00;
            full  <= 1'b0;
        end else begin
            if (cs && wr && a == 2'd1) begin
                portb <= din;
                if (din[7])
                    full <= 1'b0;                   // XT: bit 7 high clears the latch
            end
            if (kb_valid && kb_ready) begin
                code <= kb_code;
                full <= 1'b1;
            end
        end
    end

    always @* begin
        case (a)
            2'd0: dout = code;
            2'd1: dout = portb;
            2'd2: dout = {2'b00, pit2_out, 1'b0, portb[3] ? SWITCHES[7:4] : SWITCHES[3:0]};
            default: dout = 8'hFF;
        endcase
    end
endmodule
