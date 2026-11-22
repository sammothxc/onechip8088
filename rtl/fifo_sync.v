// Single-clock FIFO on one inferred block RAM (2**AW entries of DW bits).
//
// Normal (not show-ahead) mode: pulse rd while !empty, and rdata holds that entry from the next
// cycle on. Writes while full and reads while empty are ignored; the caller counts overflows.
// The read and write ports never touch the same address in the same cycle (that needs the FIFO to
// be both empty and full), so the RAM's read-during-write behaviour never matters.
module fifo_sync #(
    parameter DW = 8,
    parameter AW = 9
) (
    input  wire          clk,
    input  wire          rst,
    input  wire          wr,
    input  wire [DW-1:0] wdata,
    input  wire          rd,
    output reg  [DW-1:0] rdata,
    output wire          empty,
    output wire          full,
    output reg  [AW:0]   count
);
    reg [DW-1:0] mem [0:(1<<AW)-1];
    reg [AW-1:0] wptr;
    reg [AW-1:0] rptr;

    wire do_wr = wr && !full;
    wire do_rd = rd && !empty;

    assign empty = (count == {(AW+1){1'b0}});
    assign full  = count[AW];                  // count == 2**AW

    always @(posedge clk) begin
        if (do_wr)
            mem[wptr] <= wdata;
        if (do_rd)
            rdata <= mem[rptr];
    end

    always @(posedge clk) begin
        if (rst) begin
            wptr  <= {AW{1'b0}};
            rptr  <= {AW{1'b0}};
            count <= {(AW+1){1'b0}};
        end else begin
            if (do_wr)
                wptr <= wptr + 1'b1;
            if (do_rd)
                rptr <= rptr + 1'b1;
            if (do_wr && !do_rd)
                count <= count + 1'b1;
            else if (do_rd && !do_wr)
                count <= count - 1'b1;
        end
    end
endmodule
