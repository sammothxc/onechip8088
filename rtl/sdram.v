// SDR SDRAM controller for the OneChipBook's 32 MB x16 part (K4S561632E-class: 4 banks,
// 13-bit row, 9-bit column), at the 42.95 MHz system clock.
//
// One access at a time, closed-page: ACTIVATE, then READ or WRITE with auto-precharge. Simple and
// fast enough here: a CPU at 7.16 MHz and a serial debug link need far less than one access per
// ~7 clocks.
//
// Requester interface: hold req (with we/addr/wdata/be) until ack pulses, then drop it. For reads,
// rdata is valid with ack. addr is a 16-bit word address; be[1] enables the high byte. ready goes
// high once the power-up sequence is done; requests before that wait.
//
// Clocking: the SDRAM clock (PLL e0 on PIN_38) is this clock shifted 180 degrees, so the SDRAM
// samples commands mid-cycle: about 11 ns of setup and hold either way at 23.3 ns per clock. Read
// data is captured on the falling edge of clk (that's the SDRAM's own rising edge). With CAS
// latency 2 it is valid then, because tAC (6 ns) is far inside the 23.3 ns cycle.
//
// Burst reads (burst = 1 with a read, for cache line fills): one ACTIVATE, then READs of the 4
// words of the aligned group addr[23:2] on 4 consecutive clocks (the last with auto-precharge);
// each word comes out on rdata with an rvalid pulse and its index rword, ack with the last one.
// About 10 clocks for 4 words instead of 4 x 7.
//
// Timeline, in clk cycles (each command is registered, so it reaches the pins one cycle after
// its state):
//   ACT @0, NOP, READ+AP @2, NOP, capture @2+READ_CAP, ack    (7 clocks per read)
//   ACT @0, NOP, WRITE+AP @2 (data and DQM with it), 4 NOPs, ack (8 clocks per write)
// That covers tRCD 20 ns, tRAS 45 ns, tRC 65 ns, and tDAL = tWR + tRP.
module sdram #(
    parameter INIT_CYCLES    = 16384,   // 381 us of DESELECT at power-up (spec: >= 200 us)
    parameter REFRESH_CYCLES = 320,     // 7.45 us per refresh (spec: 8192 rows / 64 ms = 7.8 us)
    parameter READ_CAP       = 3        // cycles from the READ state to the capture state
) (
    input  wire        clk,
    input  wire        rst,

    input  wire        req,
    input  wire        we,
    input  wire [23:0] addr,
    input  wire [15:0] wdata,
    input  wire [1:0]  be,
    input  wire        burst,           // with a read: the 4 words of addr's aligned group
    output reg         ack,
    output reg  [15:0] rdata,
    output reg         rvalid,          // a word of a burst read is on rdata (also with ack)
    output reg  [1:0]  rword,           // its index
    output reg         ready,

    output wire        sdram_cke,
    output wire        sdram_cs_n,
    output wire        sdram_ras_n,
    output wire        sdram_cas_n,
    output wire        sdram_we_n,
    output reg  [1:0]  sdram_ba,
    output reg  [12:0] sdram_a,
    output reg  [1:0]  sdram_dqm,       // {UDQM, LDQM}; high masks a byte
    inout  wire [15:0] sdram_dq
);
    // {CS#, RAS#, CAS#, WE#}
    localparam [3:0] CMD_DESEL = 4'b1111;
    localparam [3:0] CMD_NOP   = 4'b0111;
    localparam [3:0] CMD_ACT   = 4'b0011;
    localparam [3:0] CMD_READ  = 4'b0101;
    localparam [3:0] CMD_WRITE = 4'b0100;
    localparam [3:0] CMD_PRE   = 4'b0010;
    localparam [3:0] CMD_REF   = 4'b0001;
    localparam [3:0] CMD_MRS   = 4'b0000;

    // Mode register: single-location write bursts (A9), CAS latency 2 (A6:4), sequential, burst 1.
    // Same value the Apple II core uses on this board.
    localparam [12:0] MODE = 13'h0220;

    localparam [14:0] RCAP_WAIT = READ_CAP - 2;

    localparam S_INIT  = 4'd0;
    localparam S_IPRE  = 4'd1;
    localparam S_IREF1 = 4'd2;
    localparam S_IREF2 = 4'd3;
    localparam S_IMRS  = 4'd4;
    localparam S_IDONE = 4'd5;
    localparam S_IDLE  = 4'd6;
    localparam S_RW    = 4'd7;
    localparam S_RCAP  = 4'd8;
    localparam S_WDONE = 4'd9;
    localparam S_WAIT  = 4'd10;
    localparam S_BREAD = 4'd11;         // burst: issuing the 4 READs
    localparam S_BWAIT = 4'd12;         // burst: the last words coming back

    reg [3:0]  cmd;
    reg [15:0] dq_out;
    reg        dq_oe;
    reg [15:0] dq_neg;                  // read data, captured on the falling edge

    assign sdram_cke   = 1'b1;
    assign sdram_cs_n  = cmd[3];
    assign sdram_ras_n = cmd[2];
    assign sdram_cas_n = cmd[1];
    assign sdram_we_n  = cmd[0];
    assign sdram_dq    = dq_oe ? dq_out : 16'bz;

    always @(negedge clk)
        dq_neg <= sdram_dq;

    reg [3:0]  state;
    reg [3:0]  next;                    // where S_WAIT goes when cnt reaches 0
    reg [14:0] cnt;
    reg [8:0]  ref_cnt;
    reg        ref_due;

    reg        l_we, l_burst;
    reg [1:0]  bk;                      // burst: next word to READ
    reg [READ_CAP-1:0] bpipe;           // burst: READs issued 1..READ_CAP clocks ago
    reg [2*READ_CAP-1:0] bidx;          // ... and their word indexes
    reg [23:0] l_addr;
    reg [15:0] l_wdata;
    reg [1:0]  l_be;

    always @(posedge clk) begin
        cmd       <= CMD_NOP;
        dq_oe     <= 1'b0;
        sdram_dqm <= 2'b00;
        ack       <= 1'b0;
        rvalid    <= 1'b0;
        // burst reads in flight: capture each word READ_CAP clocks after its READ state
        bpipe <= {bpipe[READ_CAP-2:0], 1'b0};
        bidx  <= {bidx[2*READ_CAP-3:0], 2'b00};
        if (bpipe[READ_CAP-1]) begin
            rdata  <= dq_neg;
            rvalid <= 1'b1;
            rword  <= bidx[2*READ_CAP-1:2*READ_CAP-2];
        end

        if (rst) begin
            state   <= S_INIT;
            next    <= S_INIT;
            cnt     <= INIT_CYCLES[14:0];
            cmd     <= CMD_DESEL;
            ready   <= 1'b0;
            ref_cnt <= 9'd0;
            ref_due <= 1'b0;
            sdram_a <= 13'd0;
            sdram_ba <= 2'd0;
            bpipe   <= {READ_CAP{1'b0}};
        end else begin
            if (ref_cnt == REFRESH_CYCLES - 1) begin
                ref_cnt <= 9'd0;
                if (ready)
                    ref_due <= 1'b1;
            end else
                ref_cnt <= ref_cnt + 9'd1;

            case (state)
                // ---- power-up: wait, PRECHARGE ALL, 2x AUTO REFRESH, MODE REGISTER SET
                S_INIT: begin
                    cmd <= CMD_DESEL;
                    if (cnt == 15'd0)
                        state <= S_IPRE;
                    else
                        cnt <= cnt - 15'd1;
                end
                S_IPRE: begin
                    cmd     <= CMD_PRE;
                    sdram_a <= 13'h0400;            // A10: all banks
                    cnt     <= 15'd3;
                    next    <= S_IREF1;
                    state   <= S_WAIT;
                end
                S_IREF1: begin
                    cmd   <= CMD_REF;
                    cnt   <= 15'd7;
                    next  <= S_IREF2;
                    state <= S_WAIT;
                end
                S_IREF2: begin
                    cmd   <= CMD_REF;
                    cnt   <= 15'd7;
                    next  <= S_IMRS;
                    state <= S_WAIT;
                end
                S_IMRS: begin
                    cmd      <= CMD_MRS;
                    sdram_a  <= MODE;
                    sdram_ba <= 2'd0;
                    cnt      <= 15'd3;
                    next     <= S_IDONE;
                    state    <= S_WAIT;
                end
                S_IDONE: begin
                    ready <= 1'b1;
                    state <= S_IDLE;
                end

                // ---- normal operation
                S_IDLE:
                    if (ref_due) begin
                        cmd     <= CMD_REF;             // all banks idle: auto-precharge
                        ref_due <= 1'b0;
                        cnt     <= 15'd4;               // tRFC 65 ns
                        next    <= S_IDLE;
                        state   <= S_WAIT;
                    end else if (req && !ack) begin     // !ack: the requester drops req a cycle late
                        l_we     <= we;
                        l_burst  <= burst && !we;
                        l_addr   <= addr;
                        l_wdata  <= wdata;
                        l_be     <= be;
                        cmd      <= CMD_ACT;
                        sdram_ba <= addr[10:9];
                        sdram_a  <= addr[23:11];
                        cnt      <= 15'd0;              // one NOP: tRCD
                        next     <= S_RW;
                        state    <= S_WAIT;
                    end

                S_RW: begin
                    sdram_a <= {2'b00, 1'b1, 1'b0, l_addr[8:0]};    // A10: auto-precharge
                    if (l_burst) begin
                        bk    <= 2'd0;
                    end else if (l_we) begin
                        cmd       <= CMD_WRITE;
                        dq_out    <= l_wdata;
                        dq_oe     <= 1'b1;
                        sdram_dqm <= ~l_be;
                        cnt       <= 15'd3;
                        next      <= S_WDONE;
                    end else begin
                        cmd  <= CMD_READ;
                        cnt  <= RCAP_WAIT;
                        next <= S_RCAP;
                    end
                    state <= l_burst ? S_BREAD : S_WAIT;
                end
                S_BREAD: begin                              // READ word bk (the last: precharge)
                    cmd       <= CMD_READ;
                    sdram_a   <= {2'b00, bk == 2'd3, 1'b0, l_addr[8:2], bk};
                    bpipe[0]  <= 1'b1;
                    bidx[1:0] <= bk;
                    bk        <= bk + 2'd1;
                    if (bk == 2'd3) state <= S_BWAIT;
                end
                S_BWAIT:                                    // the last word: ack with it
                    if (bpipe[READ_CAP-1] && ~|bpipe[READ_CAP-2:0]) begin
                        ack   <= 1'b1;
                        state <= S_IDLE;
                    end

                S_RCAP: begin
                    rdata <= dq_neg;
                    ack   <= 1'b1;
                    state <= S_IDLE;
                end

                S_WDONE: begin
                    ack   <= 1'b1;
                    state <= S_IDLE;
                end

                S_WAIT:
                    if (cnt == 15'd0)
                        state <= next;
                    else
                        cnt <= cnt - 15'd1;

                default:
                    state <= S_INIT;
            endcase
        end
    end
endmodule
