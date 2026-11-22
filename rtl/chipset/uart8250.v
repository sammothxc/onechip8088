// 8250/16450 UART register model for COM1 (3F8h, IRQ4). There is no serial line: transmitted
// bytes go out on tx_* (to the host link, channel 1) and received bytes arrive on rx_* (into a
// 16-byte FIFO, which the 16450 doesn't have; it just avoids drops when the host types fast).
// The baud divisor is stored and read back but has no effect.
//
//   0 RBR / THR (DLAB=0), DLL (DLAB=1)    1 IER (DLAB=0), DLM (DLAB=1)
//   2 IIR: pending = bit 0 low; 110 line status, 100 RX data, 010 THR empty, 000 modem
//   3 LCR (bit 7 DLAB)   4 MCR (bit 3 OUT2 gates the IRQ; bit 4 loopback)
//   5 LSR: DR, OE, THRE, TEMT   6 MSR: CTS, DSR, DCD always asserted   7 scratch
module uart8250 (
    input  wire       clk,
    input  wire       rst,

    input  wire       cs,               // 3F8h-3FFh
    input  wire [2:0] a,
    input  wire       wr,
    input  wire       rd,               // read strobe (pops RBR, clears IIR/LSR conditions)
    input  wire [7:0] din,
    output reg  [7:0] dout,

    output reg        tx_valid,
    output reg  [7:0] tx_data,
    input  wire       tx_ready,

    input  wire       rx_valid,
    input  wire [7:0] rx_data,
    output wire       rx_ready,

    output wire       irq
);
    reg [7:0] ier, lcr, mcr, scr, dll, dlm;
    reg       oe, thre_int;
    (* ramstyle = "logic" *) reg [7:0] fifo [0:15] /* synthesis ramstyle = "logic" */;
    reg [3:0] fw, fr;
    reg [4:0] fn;

    wire dlab = lcr[7];
    wire dr   = (fn != 5'd0);
    wire thre = !tx_valid;              // the "transmitter" takes a byte the moment it can

    // loopback: transmitted bytes come back to the receiver instead of leaving
    wire       loop    = mcr[4];
    wire       in_v    = loop ? (cs && wr && a == 3'd0 && !dlab) : rx_valid;
    wire [7:0] in_d    = loop ? din : rx_data;
    assign rx_ready = !loop && fn != 5'd16;

    wire int_ls = ier[2] && oe;
    wire int_rx = ier[0] && dr;
    wire int_tx = ier[1] && thre_int;
    wire [2:0] iid = int_ls ? 3'b110 : int_rx ? 3'b100 : int_tx ? 3'b010 : 3'b001;
    assign irq = mcr[3] && (int_ls || int_rx || int_tx);

    always @(posedge clk) begin
        if (rst) begin
            ier <= 8'h00; lcr <= 8'h00; mcr <= 8'h00; scr <= 8'h00; dll <= 8'h0C; dlm <= 8'h00;
            oe <= 1'b0; thre_int <= 1'b0; fw <= 4'd0; fr <= 4'd0; fn <= 5'd0;
            tx_valid <= 1'b0; tx_data <= 8'h00;
        end else begin
            if (tx_valid && tx_ready) begin
                tx_valid <= 1'b0;
                thre_int <= 1'b1;               // THR became empty
            end

            // receive
            if (in_v) begin
                if (fn != 5'd16) begin
                    fifo[fw] <= in_d;
                    fw <= fw + 4'd1;
                end else
                    oe <= 1'b1;
            end

            // CPU writes
            if (cs && wr) case (a)
                3'd0: if (dlab) dll <= din;
                      else if (!loop) begin
                          tx_data  <= din;
                          tx_valid <= 1'b1;
                          thre_int <= 1'b0;
                      end else
                          thre_int <= 1'b1;
                3'd1: if (dlab) dlm <= din;
                      else begin
                          if (din[1] && !ier[1] && thre) thre_int <= 1'b1;   // enabling THRE int
                          ier <= {4'd0, din[3:0]};
                      end
                3'd3: lcr <= din;
                3'd4: mcr <= {3'd0, din[4:0]};
                3'd7: scr <= din;
                default: ;
            endcase

            // CPU read side effects
            if (cs && rd) case (a)
                3'd0: if (!dlab && dr) fr <= fr + 4'd1;
                3'd2: if (iid == 3'b010) thre_int <= 1'b0;
                3'd5: oe <= 1'b0;
                default: ;
            endcase

            // FIFO count
            case ({in_v && fn != 5'd16, cs && rd && a == 3'd0 && !dlab && dr})
                2'b10: fn <= fn + 5'd1;
                2'b01: fn <= fn - 5'd1;
                default: ;
            endcase
        end
    end

    always @* begin
        case (a)
            3'd0: dout = dlab ? dll : fifo[fr];
            3'd1: dout = dlab ? dlm : ier;
            3'd2: dout = {5'd0, iid};
            3'd3: dout = lcr;
            3'd4: dout = mcr;
            3'd5: dout = {1'b0, thre && !tx_valid, thre, 3'b000, oe, dr};
            3'd6: dout = loop ? {mcr[3], mcr[2], mcr[0], mcr[1], 4'h0} : 8'hB0;  // DCD DSR CTS
            default: dout = scr;
        endcase
    end
endmodule
