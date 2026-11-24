// CPU memory cache: between xt_core's memory port and the SoC's memory arbiter.
//
// Direct-mapped, 8 KB, 8-byte lines (1024 lines of 4 words), write-through, for space 0 (SDRAM)
// below 1 MB: the CPU's own RAM, ROM copies and text memory. Everything else (the boot ROM
// overlay, video and board registers) passes straight through.
//
//   read hit:   one cycle to look up tag and data (block RAM), then ack
//   read miss:  burst-fill the line from SDRAM (4 words, sdram.v burst mode), then ack with the
//               word asked for
//   write:      to SDRAM as before (write-through: video, host and NIC never see stale data); a
//               write hit also updates the cached bytes
//
// Other writers: the host's bridge can write SDRAM while the CPU runs (link disk, ocb.py write).
// The SoC reports each such write (snoop_*); its line is invalidated before the next CPU access
// is served. A small queue holds them; if it overflows, the whole cache is cleared. (The NIC's
// buffers are above 1 MB, which the CPU can't address.) Reset clears the cache too.
//
// Port protocol on both sides (xt_core's): hold req with we/space/addr (16-bit word address) /
// wdata/be until ack pulses; read data comes with ack. Toward memory, burst asks for the 4 words
// of addr's aligned group, which come one by one with rvalid/rword before ack.
module cache (
    input  wire        clk,
    input  wire        rst,

    input  wire        c_req,
    input  wire        c_we,
    input  wire [7:0]  c_space,
    input  wire [23:0] c_addr,
    input  wire [15:0] c_wdata,
    input  wire [1:0]  c_be,
    output reg         c_ack,
    output reg  [15:0] c_rdata,

    output reg         m_req,
    output reg         m_we,
    output reg  [7:0]  m_space,
    output reg  [23:0] m_addr,
    output reg  [15:0] m_wdata,
    output reg  [1:0]  m_be,
    output reg         m_burst,
    input  wire        m_ack,
    input  wire [15:0] m_rdata,
    input  wire        m_rvalid,
    input  wire [1:0]  m_rword,

    input  wire        snoop_we,            // another master wrote SDRAM word snoop_addr
    input  wire [23:0] snoop_addr,

    output reg  [31:0] hits,                // statistics (not cleared by reset)
    output reg  [31:0] misses
);
    initial begin hits = 32'd0; misses = 32'd0; end
    localparam S_CLEAR = 3'd0, S_IDLE = 3'd1, S_LOOK = 3'd2, S_FILL = 3'd3, S_PASS = 3'd4,
               S_SNOOP = 3'd5;
    reg  [2:0]  st;

    // ------------------------------------------------------------------ storage (M4K)
    // tags: {valid, addr[18:12]} per line; data: two byte-wide RAMs, 4096 words
    (* ramstyle = "M4K" *) reg [7:0] tagram [0:1023];
    (* ramstyle = "M4K" *) reg [7:0] dlo [0:4095];
    (* ramstyle = "M4K" *) reg [7:0] dhi [0:4095];
    // Writes use the registered t_addr/d_addr. Reads use the request's own address while idle,
    // so a lookup's tag and data are there one clock after the request is taken (the RAMs
    // register their read address).
    reg  [9:0]  t_addr;  reg [7:0] t_wd;  reg t_we;  reg [7:0] t_q;
    reg  [11:0] d_addr;  reg [15:0] d_wd; reg [1:0] d_we; reg [15:0] d_q;
    wire        idle = (st == S_IDLE);
    wire [9:0]  t_ra = idle ? c_addr[11:2] : t_addr;
    wire [11:0] d_ra = idle ? c_addr[11:0] : d_addr;
    always @(posedge clk) begin
        if (t_we) tagram[t_addr] <= t_wd;
        t_q <= tagram[t_ra];
        if (d_we[0]) dlo[d_addr] <= d_wd[7:0];
        if (d_we[1]) dhi[d_addr] <= d_wd[15:8];
        d_q <= {dhi[d_ra], dlo[d_ra]};
    end

    // ------------------------------------------------------------------ snoop queue
    reg  [9:0]  sq [0:3];                   // line indexes to invalidate
    reg  [1:0]  sq_w, sq_r;
    reg  [2:0]  sq_n;
    reg         sq_over;                    // overflowed: clear everything
    wire        snoop_hit = snoop_we && snoop_addr[23:19] == 5'd0;   // below 1 MB

    // ------------------------------------------------------------------ the controller
    reg  [9:0]  clr;
    reg  [23:0] l_addr;                     // the access being served
    reg         l_we;
    reg  [15:0] l_wdata;
    reg  [1:0]  l_be;
    reg  [15:0] fill_word;                  // the word asked for, as it comes in

    wire        cacheable = (c_space == 8'd0) && (c_addr[23:19] == 5'd0);
    wire        hit       = t_q[7] && (t_q[6:0] == l_addr[18:12]);

    always @(posedge clk) begin
        c_ack <= 1'b0;
        t_we  <= 1'b0;
        d_we  <= 2'b00;

        // the snoop queue fills whenever another master writes
        if (snoop_hit) begin
            if (sq_n == 3'd4) sq_over <= 1'b1;
            else begin sq[sq_w] <= snoop_addr[11:2]; sq_w <= sq_w + 2'd1; end
        end

        if (rst) begin
            st <= S_CLEAR; clr <= 10'd0; m_req <= 1'b0; m_burst <= 1'b0;
            sq_w <= 2'd0; sq_r <= 2'd0; sq_over <= 1'b0;
        end else case (st)
            S_CLEAR: begin                                  // invalidate every line
                t_addr <= clr; t_wd <= 8'h00; t_we <= 1'b1;
                clr    <= clr + 10'd1;
                if (clr == 10'd1023) begin st <= S_IDLE; sq_over <= 1'b0; end
            end
            S_IDLE:
                if (sq_over) begin
                    st <= S_CLEAR; clr <= 10'd0;
                end else if (sq_n != 3'd0) begin            // invalidate a snooped line first
                    t_addr <= sq[sq_r]; t_wd <= 8'h00; t_we <= 1'b1;
                    sq_r   <= sq_r + 2'd1;
                end else if (c_req && !c_ack) begin
                    l_addr <= c_addr; l_we <= c_we; l_wdata <= c_wdata; l_be <= c_be;
                    if (!cacheable) begin                   // straight through
                        m_req <= 1'b1; m_we <= c_we; m_space <= c_space; m_addr <= c_addr;
                        m_wdata <= c_wdata; m_be <= c_be; m_burst <= 1'b0;
                        st <= S_PASS;
                    end else begin                          // look it up (t_ra, d_ra)
                        d_addr <= c_addr[11:0];             // (where a write hit goes)
                        st     <= S_LOOK;
                    end
                end
            S_LOOK:                                         // t_q, d_q are valid now
                if (l_we) begin                             // write-through (and update a hit)
                    if (hit) begin d_wd <= l_wdata; d_we <= l_be; end
                    m_req <= 1'b1; m_we <= 1'b1; m_space <= 8'd0; m_addr <= l_addr;
                    m_wdata <= l_wdata; m_be <= l_be; m_burst <= 1'b0;
                    st <= S_PASS;
                end else if (hit) begin
                    c_rdata <= d_q;
                    c_ack   <= 1'b1;
                    hits    <= hits + 32'd1;
                    st      <= S_IDLE;
                end else begin                              // miss: fill the line
                    m_req <= 1'b1; m_we <= 1'b0; m_space <= 8'd0; m_addr <= l_addr;
                    m_be <= 2'b11; m_burst <= 1'b1;
                    misses <= misses + 32'd1;
                    st <= S_FILL;
                end
            S_FILL: begin
                if (m_rvalid) begin
                    d_addr <= {l_addr[11:2], m_rword};
                    d_wd   <= m_rdata;
                    d_we   <= 2'b11;
                    if (m_rword == l_addr[1:0]) fill_word <= m_rdata;
                end
                if (m_ack) begin                            // (the last word came with it)
                    m_req <= 1'b0; m_burst <= 1'b0;
                    t_addr <= l_addr[11:2]; t_wd <= {1'b1, l_addr[18:12]}; t_we <= 1'b1;
                    c_rdata <= (m_rword == l_addr[1:0]) ? m_rdata : fill_word;
                    c_ack   <= 1'b1;
                    st      <= S_IDLE;
                end
            end
            S_PASS:
                if (m_ack) begin
                    m_req   <= 1'b0;
                    c_rdata <= m_rdata;
                    c_ack   <= 1'b1;
                    st      <= S_IDLE;
                end
            default: st <= S_IDLE;
        endcase

        // snoop queue count (after any push above and the pop in S_IDLE)
        sq_n <= rst ? 3'd0 : sq_n + ((snoop_hit && sq_n != 3'd4) ? 3'd1 : 3'd0)
                            - ((!rst && st == S_IDLE && !sq_over && sq_n != 3'd0) ? 3'd1 : 3'd0);
    end
endmodule
