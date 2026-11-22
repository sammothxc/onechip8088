// 8253 programmable interval timer: three counters clocked by tick (1.193182 MHz enable).
//
// Supported per counter:
//   - mode 0 (interrupt on terminal count), mode 2 (rate generator), mode 3 (square wave)
//   - modes 1, 4, 5 behave as mode 0 (the PC BIOS and ELKS don't use them)
//   - read/write LSB, MSB, or LSB then MSB; counter latch command; count 0 = 65536
//   - binary counting only (BCD bit ignored)
//   - gate (counter 2 on a PC: port 61h bit 0); gate low pauses, and a rising gate reloads in
//     modes 2 and 3
// Mode 3 here counts by one and holds OUT high for the first half of the period, which gives the
// right frequency (odd counts are off by half a tick per period, inaudible).
module pit8253 (
    input  wire       clk,
    input  wire       rst,
    input  wire       tick,             // one-cycle pulse at 1.193182 MHz

    input  wire       cs,               // ports 40h-43h
    input  wire [1:0] a,
    input  wire       wr,
    input  wire       rd,               // read strobe (advances the LSB/MSB flip-flop)
    input  wire [7:0] din,
    output wire [7:0] dout,

    input  wire [2:0] gate,
    output wire [2:0] out
);
    genvar c;
    wire [7:0] cdout [0:2];
    assign dout = cdout[a[1:0] == 2'd3 ? 0 : a[1:0]];

    generate for (c = 0; c < 3; c = c + 1) begin : ch
        reg [15:0] count, reload, latched;
        reg [2:0]  mode;
        reg [1:0]  rw;
        reg        wr_msb, rd_msb, latch_valid, running, load_pending, o;
        reg        gate_d;
        reg [7:0]  lsb_hold;

        wire sel     = cs && a == c;
        wire ctl     = cs && a == 2'd3 && din[7:6] == c;
        wire [15:0] rv = latch_valid ? latched : count;
        assign cdout[c] = ((rw == 2'd3) ? rd_msb : (rw == 2'd2)) ? rv[15:8] : rv[7:0];
        assign out[c]   = o;

        wire [2:0] m = (mode[1:0] == 2'd2) ? 3'd2 : (mode[1:0] == 2'd3) ? 3'd3 : 3'd0;
        wire [16:0] period = (reload == 16'd0) ? 17'h10000 : {1'b0, reload};

        always @(posedge clk) begin
            if (rst) begin
                count <= 16'd0; reload <= 16'd0; latched <= 16'd0; mode <= 3'd0; rw <= 2'd3;
                wr_msb <= 1'b0; rd_msb <= 1'b0; latch_valid <= 1'b0; running <= 1'b0;
                load_pending <= 1'b0; o <= 1'b1; gate_d <= 1'b0; lsb_hold <= 8'd0;
            end else begin
                gate_d <= gate[c];

                if (wr && ctl) begin
                    if (din[5:4] == 2'b00) begin                // counter latch
                        if (!latch_valid) begin
                            latched     <= count;
                            latch_valid <= 1'b1;
                        end
                    end else begin
                        rw <= din[5:4];
                        mode <= din[3:1];
                        wr_msb <= 1'b0; rd_msb <= 1'b0; latch_valid <= 1'b0;
                        running <= 1'b0;
                        o <= (din[3:1] == 3'd0) ? 1'b0 : 1'b1;
                    end
                end else if (wr && sel) begin
                    case (rw)
                        2'd1: begin reload <= {reload[15:8], din}; load_pending <= 1'b1; end
                        2'd2: begin reload <= {din, reload[7:0]};  load_pending <= 1'b1; end
                        default:
                            if (!wr_msb) begin
                                lsb_hold <= din;
                                wr_msb   <= 1'b1;
                                if (m == 3'd0) o <= 1'b0;           // mode 0: writing stops it
                            end else begin
                                reload       <= {din, lsb_hold};
                                wr_msb       <= 1'b0;
                                load_pending <= 1'b1;
                            end
                    endcase
                end

                if (rd && sel) begin
                    if (rw == 2'd3) rd_msb <= ~rd_msb;
                    if (rw != 2'd3 || rd_msb) latch_valid <= 1'b0;  // latch consumed
                end

                if (gate[c] && !gate_d && (m == 3'd2 || m == 3'd3) && running)
                    load_pending <= 1'b1;                   // gate rising edge retriggers

                if (tick) begin
                    if (load_pending) begin
                        count        <= reload;
                        load_pending <= 1'b0;
                        running      <= 1'b1;
                        if (m == 3'd0) o <= 1'b0;
                        else o <= 1'b1;
                    end else if (running && gate[c]) begin
                        case (m)
                            3'd0: begin
                                count <= count - 16'd1;
                                if (count == 16'd1) o <= 1'b1;
                            end
                            3'd2: begin
                                if (count == 16'd1) begin
                                    o     <= 1'b0;              // one tick low, then reload
                                    count <= reload;
                                end else begin
                                    o     <= 1'b1;
                                    count <= count - 16'd1;
                                end
                            end
                            default: begin                       // mode 3
                                if (count == 16'd1) begin
                                    count <= reload;
                                    o     <= 1'b1;
                                end else begin
                                    count <= count - 16'd1;
                                    if ({1'b0, count} - 17'd1 <= period[16:1]) o <= 1'b0;
                                end
                            end
                        endcase
                    end
                end
            end
        end
    end endgenerate
endmodule
