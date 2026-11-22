// 8N1 UART receiver with a runtime bit period.
//
// div is the bit period in clk cycles (64.43 MHz / 115200 -> 559). It must be at least 16 and
// must not change while a byte is arriving. The input goes through a 2-flop synchronizer. A falling
// edge starts a frame; the start bit is re-checked at its centre (glitch reject), then the 8 data
// bits and the stop bit are each sampled once at their centres.
//
// valid pulses for one cycle when a good frame is in data. ferr pulses instead when the stop bit
// is low: wrong baud, a break, or noise. After the stop-bit sample the receiver is immediately
// ready for the next start bit, so a sender running slightly fast is fine.
module uart_rx (
    input  wire        clk,
    input  wire        rst,
    input  wire [15:0] div,
    input  wire        rxd,      // asynchronous
    output reg  [7:0]  data,
    output reg         valid,
    output reg         ferr
);
    // rx_s may be metastable; rx_q is the clean signal; rx_d is rx_q one cycle ago.
    reg rx_s, rx_q, rx_d;
    always @(posedge clk) begin
        if (rst) begin
            rx_s <= 1'b1;
            rx_q <= 1'b1;
            rx_d <= 1'b1;
        end else begin
            rx_s <= rxd;
            rx_q <= rx_s;
            rx_d <= rx_q;
        end
    end

    localparam S_IDLE  = 2'd0;
    localparam S_START = 2'd1;
    localparam S_DATA  = 2'd2;
    localparam S_STOP  = 2'd3;

    reg [1:0]  state;
    reg [15:0] cnt;      // cycles left until the next sample point
    reg [2:0]  bitn;
    reg [7:0]  shift;

    always @(posedge clk) begin
        valid <= 1'b0;
        ferr  <= 1'b0;
        if (rst) begin
            state <= S_IDLE;
            cnt   <= 16'd0;
            bitn  <= 3'd0;
            shift <= 8'd0;
            data  <= 8'd0;
        end else begin
            case (state)
                S_IDLE:
                    if (rx_d && !rx_q) begin
                        cnt   <= {1'b0, div[15:1]} - 16'd1;   // half a bit: start-bit centre
                        state <= S_START;
                    end

                S_START:
                    if (cnt != 16'd0)
                        cnt <= cnt - 16'd1;
                    else if (rx_q)
                        state <= S_IDLE;                       // glitch, not a start bit
                    else begin
                        cnt   <= div - 16'd1;
                        bitn  <= 3'd0;
                        state <= S_DATA;
                    end

                S_DATA:
                    if (cnt != 16'd0)
                        cnt <= cnt - 16'd1;
                    else begin
                        cnt   <= div - 16'd1;
                        shift <= {rx_q, shift[7:1]};           // LSB first
                        bitn  <= bitn + 3'd1;
                        if (bitn == 3'd7)
                            state <= S_STOP;
                    end

                S_STOP:
                    if (cnt != 16'd0)
                        cnt <= cnt - 16'd1;
                    else begin
                        if (rx_q) begin
                            data  <= shift;
                            valid <= 1'b1;
                        end else
                            ferr <= 1'b1;
                        state <= S_IDLE;
                    end
            endcase
        end
    end
endmodule
