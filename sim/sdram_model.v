// Behavioral SDR SDRAM (x16, 4 banks, 13-bit row, 9-bit column, CAS latency 2) for testbenches.
//
// It checks what our controller relies on and reports each violation with $display and
// `errors`:
//   - commands before init (PRECHARGE ALL, then 2 AUTO REFRESH, then MRS with CL2 / burst 1);
//   - ACTIVATE on an open bank;
//   - READ/WRITE on a closed bank, or sooner than tRCD (2 clocks here) after ACTIVATE;
//   - tRC between ACTIVATEs to one bank;
//   - AUTO REFRESH with a bank open, and refresh gaps longer than REF_MAX clocks.
// Read data is driven tAC after the first clock edge after READ and held tOH past the second,
// like the real part. Storage covers {bank, row[7:0], col} (512K words = the PC's 1 MB);
// tests stay inside it.
`timescale 1ns/1ps
module sdram_model #(
    parameter real T_AC    = 6.0,
    parameter real T_OH    = 2.5,
    parameter      REF_MAX = 340        // 7.8 us at 42.95 MHz is 335 clocks
) (
    input  wire        clk,
    input  wire        cke,
    input  wire        cs_n,
    input  wire        ras_n,
    input  wire        cas_n,
    input  wire        we_n,
    input  wire [1:0]  ba,
    input  wire [12:0] a,
    input  wire [1:0]  dqm,
    inout  wire [15:0] dq
);
    reg [15:0] mem [0:(1<<19)-1];
    integer    errors = 0;
    integer    reads = 0, writes = 0, refreshes = 0;

    reg        open   [0:3];
    reg [12:0] row    [0:3];
    integer    act_at [0:3];
    integer    pre_at [0:3];            // clock count when an auto-precharge completes
    integer    cyc = 0;
    integer    last_ref = 0;

    reg        init_pre = 0;
    integer    init_refs = 0;
    reg        mode_ok = 0;

    reg [15:0] dq_drv;
    reg        dq_en = 0;
    assign dq = dq_en ? dq_drv : 16'bz;
`ifndef VERILATOR
    // An undriven bus reads as junk, not X (Icarus). Verilator ignores drive strengths and
    // would OR this into real data, so there the idle bus is just 0/Z.
    assign (weak0, weak1) dq = 16'h5A5A;
`endif

    integer i;
    initial for (i = 0; i < 4; i = i + 1) begin
        open[i] = 0; row[i] = 0; act_at[i] = -100; pre_at[i] = -100;
    end

    task fail(input [8*48-1:0] msg);
        begin
            $display("SDRAM MODEL @%0t: %0s", $time, msg);
            errors = errors + 1;
        end
    endtask

    function [18:0] idx(input [1:0] b, input [12:0] r, input [8:0] c);
        idx = {b, r[7:0], c};
    endfunction

    wire [3:0] cmd = {cs_n, ras_n, cas_n, we_n};

    // Read pipeline: data driven tAC after edge READ+1, released tOH after edge READ+2.
    reg        rd_p1 = 0, rd_p2 = 0;
    reg [15:0] rd_v1;
    always @(posedge clk) begin
        rd_p2 <= rd_p1;
        if (rd_p2)
            dq_en <= #(T_OH) 1'b0;
        if (rd_p1) begin
            dq_drv <= #(T_AC) rd_v1;
            dq_en  <= #(T_AC) 1'b1;
        end
    end

    always @(posedge clk) begin
        rd_p1 <= 1'b0;
        cyc = cyc + 1;
        // auto-precharge completion
        for (i = 0; i < 4; i = i + 1)
            if (open[i] && pre_at[i] >= 0 && cyc >= pre_at[i]) begin
                open[i] = 0; pre_at[i] = -100;
            end

        if (mode_ok && cyc - last_ref > REF_MAX) begin
            fail("refresh interval exceeded");
            last_ref = cyc;
        end

        if (cke && !cs_n) case (cmd)
            4'b0111: ;                                              // NOP
            4'b0010: begin                                          // PRECHARGE
                if (a[10]) begin
                    for (i = 0; i < 4; i = i + 1) open[i] = 0;
                    init_pre = 1;
                end else open[ba] = 0;
            end
            4'b0001: begin                                          // AUTO REFRESH
                if (open[0] || open[1] || open[2] || open[3]) fail("REFRESH with a bank open");
                if (!init_pre) fail("REFRESH before PRECHARGE ALL");
                init_refs = init_refs + 1;
                refreshes = refreshes + 1;
                last_ref = cyc;
            end
            4'b0000: begin                                          // MODE REGISTER SET
                if (init_refs < 2) fail("MRS before 2 refreshes");
                if (a[6:4] != 3'd2) fail("MRS: CAS latency is not 2");
                if (a[2:0] != 3'd0) fail("MRS: burst length is not 1");
                mode_ok = 1;
                last_ref = cyc;
            end
            4'b0011: begin                                          // ACTIVATE
                if (!mode_ok) fail("ACTIVATE before MRS");
                if (open[ba]) fail("ACTIVATE on an open bank");
                if (cyc - act_at[ba] < 3) fail("tRC violated");
                open[ba] = 1; row[ba] = a; act_at[ba] = cyc;
            end
            4'b0101, 4'b0100: begin                                 // READ / WRITE
                if (!open[ba]) fail("READ/WRITE on a closed bank");
                if (cyc - act_at[ba] < 2) fail("tRCD violated");
                if (we_n) begin
                    reads = reads + 1;
                    rd_v1 <= mem[idx(ba, row[ba], a[8:0])];
                    rd_p1 <= 1'b1;
                    if (a[10]) pre_at[ba] = cyc + 2;
                end else begin
                    writes = writes + 1;
                    if (!dqm[0]) mem[idx(ba, row[ba], a[8:0])][7:0]  = dq[7:0];
                    if (!dqm[1]) mem[idx(ba, row[ba], a[8:0])][15:8] = dq[15:8];
                    if (a[10]) pre_at[ba] = cyc + 3;                // tWR + tRP
                end
            end
            default: fail("unknown command");
        endcase
    end
endmodule
