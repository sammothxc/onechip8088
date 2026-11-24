// sdram.v burst reads against the SDRAM model: single writes, then burst reads of 4-word groups
// (and single reads around them); every word and its index must match. The SDRAM clock is the
// system clock inverted, as the PLL's e0 output on the board.
`timescale 1ns/1ps
module tb_sdram_burst;
    reg clk = 0; always #11.64 clk = ~clk;          // 42.95 MHz
    reg rst = 1;
    reg req = 0, we = 0, burst = 0; reg [23:0] addr = 0; reg [15:0] wdata = 0; reg [1:0] be = 2'b11;
    wire ack, ready, rvalid; wire [15:0] rdata; wire [1:0] rword;
    wire cke, cs_n, ras_n, cas_n, we_n; wire [1:0] ba, dqm; wire [12:0] a; wire [15:0] dq;
    sdram #(.INIT_CYCLES(200)) dut (.clk (clk), .rst (rst), .req (req), .we (we), .addr (addr),
        .wdata (wdata), .be (be), .burst (burst), .ack (ack), .rdata (rdata), .rvalid (rvalid),
        .rword (rword), .ready (ready), .sdram_cke (cke), .sdram_cs_n (cs_n), .sdram_ras_n (ras_n),
        .sdram_cas_n (cas_n), .sdram_we_n (we_n), .sdram_ba (ba), .sdram_a (a), .sdram_dqm (dqm),
        .sdram_dq (dq));
    sdram_model ram (.clk (~clk), .cke (cke), .cs_n (cs_n), .ras_n (ras_n), .cas_n (cas_n),
        .we_n (we_n), .ba (ba), .a (a), .dqm (dqm), .dq (dq));

    integer errors = 0, i, k, got_n;
    reg [15:0] got [0:3];
    reg [3:0]  seen;
    always @(posedge clk) if (rvalid) begin got[rword] <= rdata; seen[rword] <= 1'b1; end

    task wr(input [23:0] ad, input [15:0] d);
        begin @(posedge clk); req <= 1; we <= 1; burst <= 0; addr <= ad; wdata <= d;
              @(posedge clk); while (!ack) @(posedge clk); req <= 0; end
    endtask
    task rd(input [23:0] ad, output [15:0] d);
        begin @(posedge clk); req <= 1; we <= 0; burst <= 0; addr <= ad;
              @(posedge clk); while (!ack) @(posedge clk); d = rdata; req <= 0; end
    endtask
    task brd(input [23:0] ad);
        begin seen = 0; @(posedge clk); req <= 1; we <= 0; burst <= 1; addr <= ad;
              @(posedge clk); while (!ack) @(posedge clk); req <= 0; burst <= 0;
              @(posedge clk); end
    endtask
    reg [15:0] d;
    initial begin
        repeat (4) @(posedge clk); rst = 0;
        wait (ready);
        for (k = 0; k < 3; k = k + 1)                       // three groups, one in another row
            for (i = 0; i < 4; i = i + 1)
                wr((k == 2 ? 24'h012340 : 24'h000100) + k * 4 + i, 16'hA000 + k * 16 + i);
        for (k = 0; k < 3; k = k + 1) begin
            brd((k == 2 ? 24'h012340 : 24'h000100) + k * 4 + 1);   // any word of the group
            if (seen !== 4'hF) begin errors = errors + 1; $display("FAIL burst %0d: words seen %b", k, seen); end
            for (i = 0; i < 4; i = i + 1)
                if (got[i] !== 16'hA000 + k * 16 + i) begin
                    errors = errors + 1; $display("FAIL burst %0d word %0d: %h", k, i, got[i]);
                end
            rd(24'h000101, d);                              // a single read in between still works
            if (d !== 16'hA001) begin errors = errors + 1; $display("FAIL single read: %h", d); end
        end
        repeat (400) @(posedge clk);                        // refreshes keep happening
        brd(24'h000104);
        for (i = 0; i < 4; i = i + 1)
            if (got[i] !== 16'hA010 + i) begin errors = errors + 1; $display("FAIL late burst word %0d: %h", i, got[i]); end
        $display("tb_sdram_burst: %0s (%0d errors, %0d model violations)",
                 (errors || ram.errors) ? "FAILED" : "PASSED", errors, ram.errors);
        $finish;
    end
    initial begin #2000000 $display("TIMEOUT"); $finish; end
endmodule
