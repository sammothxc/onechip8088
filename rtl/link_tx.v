// Link transmitter: wraps a byte stream in a SLIP frame with a CRC-16 trailer.
//
// Feed payload bytes with in_valid/in_ready and mark the frame's last byte with in_last. Output:
// END, the escaped payload, the escaped CRC (big-endian), END. idle is high when nothing is queued
// (the UART may still be shifting out the final byte).
module link_tx (
    input  wire       clk,
    input  wire       rst,
    input  wire       in_valid,
    input  wire [7:0] in_data,
    input  wire       in_last,
    output wire       in_ready,

    output reg        out_valid,
    output reg  [7:0] out_data,
    input  wire       out_ready,

    output wire       idle
);
    localparam [7:0] SLIP_END     = 8'hC0;
    localparam [7:0] SLIP_ESC     = 8'hDB;
    localparam [7:0] SLIP_ESC_END = 8'hDC;
    localparam [7:0] SLIP_ESC_ESC = 8'hDD;

    localparam T_IDLE = 3'd0;
    localparam T_PAY  = 3'd1;
    localparam T_CRCH = 3'd2;
    localparam T_CRCL = 3'd3;
    localparam T_END  = 3'd4;

    reg [2:0]  state;
    reg [15:0] crc;
    reg        pend_valid;              // second byte of an escape sequence
    reg [7:0]  pend_data;

    wire       out_free = !out_valid || out_ready;
    wire       can_emit = out_free && !pend_valid;
    wire [15:0] crc_next;

    assign in_ready = can_emit && (state == T_PAY);
    assign idle     = (state == T_IDLE) && !out_valid && !pend_valid;

    crc16_byte crc_u (.crc_in(crc), .d(in_data), .crc_out(crc_next));

    // Emit x, escaping it if needed.
    task emit;
        input [7:0] x;
        begin
            out_valid <= 1'b1;
            if (x == SLIP_END || x == SLIP_ESC) begin
                out_data   <= SLIP_ESC;
                pend_data  <= (x == SLIP_END) ? SLIP_ESC_END : SLIP_ESC_ESC;
                pend_valid <= 1'b1;
            end else
                out_data <= x;
        end
    endtask

    always @(posedge clk) begin
        if (rst) begin
            state      <= T_IDLE;
            crc        <= 16'hFFFF;
            out_valid  <= 1'b0;
            out_data   <= 8'h00;
            pend_valid <= 1'b0;
            pend_data  <= 8'h00;
        end else begin
            if (out_valid && out_ready)
                out_valid <= 1'b0;

            if (out_free && pend_valid) begin
                out_valid  <= 1'b1;
                out_data   <= pend_data;
                pend_valid <= 1'b0;
            end else if (can_emit) begin
                case (state)
                    T_IDLE:
                        if (in_valid) begin
                            out_valid <= 1'b1;
                            out_data  <= SLIP_END;      // opening END flushes line noise
                            crc       <= 16'hFFFF;
                            state     <= T_PAY;
                        end
                    T_PAY:
                        if (in_valid) begin
                            emit(in_data);
                            crc <= crc_next;
                            if (in_last)
                                state <= T_CRCH;
                        end
                    T_CRCH: begin
                        emit(crc[15:8]);
                        state <= T_CRCL;
                    end
                    T_CRCL: begin
                        emit(crc[7:0]);
                        state <= T_END;
                    end
                    T_END: begin
                        out_valid <= 1'b1;
                        out_data  <= SLIP_END;
                        state     <= T_IDLE;
                    end
                    default:
                        state <= T_IDLE;
                endcase
            end
        end
    end
endmodule
