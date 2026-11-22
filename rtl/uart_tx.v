// 8N1 UART transmitter with a runtime bit period and a valid/ready input.
//
// A byte transfers on any cycle where in_valid && in_ready. in_ready is high when idle and also
// in the last cycle of the stop bit, so back-to-back bytes go out with exactly one stop bit and no
// gap. (A start/busy handshake would add a cycle or two per byte, which is about 1% at 3 Mbaud
// and would let an echo FIFO creep up.)
//
// div is the bit period in clk cycles. Change it only while busy is low.
module uart_tx (
    input  wire        clk,
    input  wire        rst,
    input  wire [15:0] div,
    input  wire [7:0]  in_data,
    input  wire        in_valid,
    output wire        in_ready,
    output reg         txd,
    output wire        busy
);
    reg        active;
    reg [15:0] cnt;      // cycles left in the current bit
    reg [3:0]  bitn;     // 0 = start, 1..8 = data, 9 = stop
    reg [8:0]  shift;    // bits still to send: data LSB first, then the stop bit

    wire last = active && (cnt == 16'd0) && (bitn == 4'd9);

    assign in_ready = !active || last;
    assign busy     = active;

    always @(posedge clk) begin
        if (rst) begin
            active <= 1'b0;
            txd    <= 1'b1;
            cnt    <= 16'd0;
            bitn   <= 4'd0;
            shift  <= 9'h1FF;
        end else if (in_valid && in_ready) begin
            active <= 1'b1;
            txd    <= 1'b0;                     // start bit
            shift  <= {1'b1, in_data};
            cnt    <= div - 16'd1;
            bitn   <= 4'd0;
        end else if (active) begin
            if (cnt != 16'd0)
                cnt <= cnt - 16'd1;
            else if (bitn == 4'd9)
                active <= 1'b0;                 // stop bit has had its full period
            else begin
                txd   <= shift[0];
                shift <= {1'b1, shift[8:1]};
                cnt   <= div - 16'd1;
                bitn  <= bitn + 4'd1;
            end
        end
    end
endmodule
