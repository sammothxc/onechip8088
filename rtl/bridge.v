// Debug bridge, channel 0: runs host commands from link_rx frames and answers through link_tx.
// Wire format and opcodes: docs/link-protocol.md.
//
// One request at a time. The frame buffer belongs to this block from frame_ok until that frame
// is handled (busy low), and link_rx drops anything that arrives meanwhile. The host waits for
// each response. A frame that completes while a COM1 frame is going out is latched and handled
// next.
//
// Channel 1 is COM1 (optional, COM=1): host frames {01, bytes...} feed com_rx_*, and whatever
// the UART transmits (com_tx_*, from a FIFO with com_tx_n entries) goes to the host as
// {01, up to 32 bytes} whenever the bridge has nothing else to do.
//
// Baud changes use the linktest scheme: BAUD answers at the old rate, switches once that answer
// is out, then expects any good frame at the new rate within 2^TRIAL_LOG2 clocks (3.1 s).
// Otherwise it reverts to the last rate that worked.
module bridge #(
    parameter        AW         = 9,
    parameter [31:0] CLK_HZ     = 32'd42954540,
    parameter [15:0] DIV_BOOT   = 16'd373,         // 42.95 MHz / 373 = 115,159 baud
    parameter        TRIAL_LOG2 = 27,
    parameter [7:0]  DESIGN_ID  = 8'd1             // 1 = M1 probe
) (
    input  wire          clk,
    input  wire          rst,

    input  wire          frame_ok,
    input  wire [AW:0]   frame_len,
    output wire          busy,
    output reg  [AW-1:0] buf_raddr,
    input  wire [7:0]    buf_rdata,

    output reg           tx_valid,
    output reg  [7:0]    tx_data,
    output reg           tx_last,
    input  wire          tx_ready,
    input  wire          tx_idle,
    input  wire          uart_busy,

    output reg  [15:0]   div,
    output reg           trial,

    output reg           mreq,
    output reg           mwe,
    output reg  [7:0]    mspace,            // address byte 3: 0 SDRAM, 1 VRAM, 2 video regs
    output reg  [23:0]   maddr,
    output reg  [15:0]   mwdata,
    output reg  [1:0]    mbe,               // byte lanes: written, or (reads) the one wanted
    input  wire          mack,
    input  wire [15:0]   mrdata,
    input  wire          mready,

    output reg  [7:0]    spi_div,           // SCLK half-period in clocks
    output reg           spi_cs,            // 1 = chip select asserted (SD CS# low)
    output reg           spi_start,
    output reg  [7:0]    spi_tx,
    input  wire [7:0]    spi_rx,
    input  wire          spi_done,
    input  wire          spi_busy,

    input  wire          com_tx_valid,      // COM1 -> host (FIFO head)
    input  wire [7:0]    com_tx_data,
    input  wire [4:0]    com_tx_n,
    output wire          com_tx_pop,
    output reg           com_rx_valid,      // host -> COM1
    output reg  [7:0]    com_rx_data,
    input  wire          com_rx_ready,

    input  wire          eth_tx_req,        // a network frame (channel 2) is waiting: send it
    input  wire          eth_tx_valid,      // byte by byte; eth_tx_last marks its end
    input  wire [7:0]    eth_tx_data,
    input  wire          eth_tx_last,
    output wire          eth_tx_pop
);
    localparam [7:0] OP_PING    = 8'h00;
    localparam [7:0] OP_READ    = 8'h01;
    localparam [7:0] OP_WRITE   = 8'h02;
    localparam [7:0] OP_MEMTEST = 8'h03;
    localparam [7:0] OP_BAUD    = 8'h04;
    localparam [7:0] OP_SPI     = 8'h05;

    localparam [7:0] ST_OK       = 8'd0;
    localparam [7:0] ST_BADOP    = 8'd1;
    localparam [7:0] ST_BADLEN   = 8'd2;
    localparam [7:0] ST_BADARG   = 8'd3;
    localparam [7:0] ST_NOTREADY = 8'd4;
    localparam [7:0] ST_TIMEOUT  = 8'd5;

    localparam [7:0] PROTO_VER = 8'd1;
    localparam HDR_BYTES = 13;              // chan, op, tag + up to 10 argument bytes

    localparam B_IDLE    = 5'd0;
    localparam B_LOAD    = 5'd1;
    localparam B_DECODE  = 5'd2;
    localparam B_HDR     = 5'd3;
    localparam B_PING    = 5'd4;
    localparam B_RD_REQ  = 5'd5;
    localparam B_RD_WAIT = 5'd6;
    localparam B_RD_SEND = 5'd7;
    localparam B_WR_NEXT = 5'd8;
    localparam B_WR_F1   = 5'd9;
    localparam B_WR_F2   = 5'd10;
    localparam B_WR_WAIT = 5'd11;
    localparam B_MT_FILL = 5'd12;
    localparam B_MT_FW   = 5'd13;
    localparam B_MT_VER  = 5'd14;
    localparam B_MT_VW   = 5'd15;
    localparam B_MT_BODY = 5'd16;
    localparam B_BAUD    = 5'd17;
    localparam B_SP_SKIP = 5'd18;
    localparam B_SP_SKW  = 5'd19;
    localparam B_SP_NEXT = 5'd20;
    localparam B_SP_F1   = 5'd21;
    localparam B_SP_F2   = 5'd22;
    localparam B_SP_WAIT = 5'd23;
    localparam B_SP_SEND = 5'd24;
    localparam B_CRX     = 5'd25;           // channel 1 in: buffer bytes to COM1
    localparam B_CRX_F1  = 5'd26;
    localparam B_CRX_F2  = 5'd27;
    localparam B_CTX_HDR = 5'd28;           // channel 1 out: COM1 bytes to the host
    localparam B_CTX     = 5'd29;
    localparam B_ETX_HDR = 5'd30;           // channel 2 out: a network frame (ne2k)
    localparam B_ETX     = 5'd31;

    reg [4:0] state;
    reg       pend;                         // a frame arrived while a COM1 frame was going out
    reg [AW:0] pend_len;
    assign busy = pend || (state != B_IDLE && state != B_CTX_HDR && state != B_CTX &&
                           state != B_ETX_HDR && state != B_ETX);

    reg [5:0]  ctx_n;                       // COM1 bytes in the current outgoing frame
    reg [AW:0] crx_k;

    // ---------------------------------------------------------------- request header
    reg [8*HDR_BYTES-1:0] hdr;
    reg [3:0]  ld_i, ld_n;
    reg        ld_v1, ld_v2;
    reg [AW:0] plen;                        // frame length without the CRC

    wire [7:0]  h_op  = hdr[8*(HDR_BYTES-1)-1 -: 8];
    wire [7:0]  h_tag = hdr[8*(HDR_BYTES-2)-1 -: 8];
    wire [7:0]  h_chan = hdr[8*HDR_BYTES-1 -: 8];
    // Request byte i is hdr[8*(HDR_BYTES-i)-1 -: 8]; arguments start at byte 3.
    wire [31:0] arg32a = hdr[8*(HDR_BYTES-3)-1 -: 32];     // bytes 3..6
    wire [31:0] arg32b = hdr[8*(HDR_BYTES-7)-1 -: 32];     // bytes 7..10
    wire [15:0] arg16a = hdr[8*(HDR_BYTES-3)-1 -: 16];     // bytes 3..4
    wire [15:0] arg16b = hdr[8*(HDR_BYTES-7)-1 -: 16];     // bytes 7..8
    wire [15:0] arg16c = hdr[8*(HDR_BYTES-11)-1 -: 16];    // bytes 11..12
    wire [7:0]  sp_a_flags = hdr[8*(HDR_BYTES-3)-1 -: 8];  // SPI: byte 3
    wire [7:0]  sp_a_skip  = hdr[8*(HDR_BYTES-4)-1 -: 8];  //      byte 4
    wire [7:0]  sp_a_div   = hdr[8*(HDR_BYTES-5)-1 -: 8];  //      byte 5
    wire [15:0] sp_a_count = hdr[8*(HDR_BYTES-6)-1 -: 16]; //      bytes 6..7

    // ---------------------------------------------------------------- response state
    reg [7:0]  r_op, r_tag, r_status;
    reg [1:0]  hdr_i;
    reg        hdr_last;                    // response has no body
    reg [4:0]  after_hdr;
    reg [3:0]  body_i;

    // READ / WRITE
    reg [31:0] m_addr;                      // {space, byte address}
    reg [15:0] rd_left;
    reg [15:0] rword;
    reg [AW:0] wr_k;

    // MEMTEST
    reg [23:0] mt_start, mt_addr;
    reg [31:0] mt_count, mt_left;
    reg [15:0] mt_seed, lfsr;
    reg [31:0] mt_errors;
    reg [23:0] mt_first;
    reg [15:0] mt_exp, mt_got;
    wire [15:0] lfsr_next = {1'b0, lfsr[15:1]} ^ (lfsr[0] ? 16'hB400 : 16'h0000);

    // SPI
    reg [7:0]  sp_flags, sp_skipval, sp_rbyte;
    reg [15:0] sp_count, sp_k, sp_tries;
    reg [AW:0] sp_ntx;                      // tx bytes supplied in the request

    // BAUD
    reg [15:0] div_ok, div_new;
    reg [TRIAL_LOG2:0] trial_cnt;

    // ---------------------------------------------------------------- TX byte mux
    // These take every value they use as an argument: neither Quartus nor always @* tracks
    // module signals read inside a function body.
    function [7:0] ping_byte;
        input [3:0]  i;
        input [15:0] d;
        input        tr, rdy;
        case (i)
            4'd0:  ping_byte = "O";
            4'd1:  ping_byte = "C";
            4'd2:  ping_byte = "8";
            4'd3:  ping_byte = "6";
            4'd4:  ping_byte = PROTO_VER;
            4'd5:  ping_byte = DESIGN_ID;
            4'd6:  ping_byte = CLK_HZ[31:24];
            4'd7:  ping_byte = CLK_HZ[23:16];
            4'd8:  ping_byte = CLK_HZ[15:8];
            4'd9:  ping_byte = CLK_HZ[7:0];
            4'd10: ping_byte = d[15:8];
            4'd11: ping_byte = d[7:0];
            default: ping_byte = {6'd0, tr, rdy};
        endcase
    endfunction

    function [7:0] mt_byte;
        input [3:0]  i;
        input [31:0] errs;
        input [23:0] first;
        input [15:0] e, g;
        case (i)
            4'd0:  mt_byte = errs[31:24];
            4'd1:  mt_byte = errs[23:16];
            4'd2:  mt_byte = errs[15:8];
            4'd3:  mt_byte = errs[7:0];
            4'd4:  mt_byte = 8'd0;
            4'd5:  mt_byte = first[23:16];
            4'd6:  mt_byte = first[15:8];
            4'd7:  mt_byte = first[7:0];
            4'd8:  mt_byte = e[15:8];
            4'd9:  mt_byte = e[7:0];
            4'd10: mt_byte = g[15:8];
            default: mt_byte = g[7:0];
        endcase
    endfunction

    always @* begin
        tx_valid = 1'b0;
        tx_data  = 8'h00;
        tx_last  = 1'b0;
        case (state)
            B_HDR: begin
                tx_valid = 1'b1;
                tx_data  = (hdr_i == 2'd0) ? 8'h00 :
                           (hdr_i == 2'd1) ? (r_op | 8'h80) :
                           (hdr_i == 2'd2) ? r_tag : r_status;
                tx_last  = (hdr_i == 2'd3) && hdr_last;
            end
            B_PING: begin
                tx_valid = 1'b1;
                tx_data  = ping_byte(body_i, div, trial, mready);
                tx_last  = (body_i == 4'd12);
            end
            B_RD_SEND: begin
                tx_valid = 1'b1;
                tx_data  = m_addr[0] ? rword[15:8] : rword[7:0];    // little-endian, like x86
                tx_last  = (rd_left == 16'd1);
            end
            B_CTX_HDR: begin
                tx_valid = 1'b1;
                tx_data  = 8'h01;
            end
            B_CTX: begin
                tx_valid = 1'b1;
                tx_data  = com_tx_data;
                tx_last  = (ctx_n == 6'd31) || (com_tx_n == 5'd1);
            end
            B_ETX_HDR: begin
                tx_valid = 1'b1;
                tx_data  = 8'h02;
            end
            B_ETX: begin                        // (waits, mid-frame, if the NIC is behind)
                tx_valid = eth_tx_valid;
                tx_data  = eth_tx_data;
                tx_last  = eth_tx_last;
            end
            B_SP_SEND: begin
                tx_valid = 1'b1;
                tx_data  = sp_rbyte;
                tx_last  = (sp_k == sp_count - 16'd1);
            end
            B_MT_BODY: begin
                tx_valid = 1'b1;
                tx_data  = mt_byte(body_i, mt_errors, mt_first, mt_exp, mt_got);
                tx_last  = (body_i == 4'd11);
            end
            default: ;
        endcase
    end

    wire fire = tx_valid && tx_ready;
    assign com_tx_pop = fire && (state == B_CTX);
    assign eth_tx_pop = fire && (state == B_ETX);

    // ---------------------------------------------------------------- main FSM
    task respond;                           // send the 4-byte header, then go to `nxt`
        input [7:0] status;
        input       last;
        input [4:0] nxt;
        begin
            r_status  <= status;
            hdr_last  <= last;
            after_hdr <= nxt;
            hdr_i     <= 2'd0;
            state     <= B_HDR;
        end
    endtask

    always @(posedge clk) begin
        if (rst) begin
            state     <= B_IDLE;
            buf_raddr <= {AW{1'b0}};
            div       <= DIV_BOOT;
            div_ok    <= DIV_BOOT;
            div_new   <= DIV_BOOT;
            trial     <= 1'b0;
            trial_cnt <= {(TRIAL_LOG2+1){1'b0}};
            mreq      <= 1'b0;
            mwe       <= 1'b0;
            mspace    <= 8'd0;
            maddr     <= 24'd0;
            mwdata    <= 16'd0;
            mbe       <= 2'b11;
            spi_div   <= 8'd54;                 // ~400 kHz: safe for SD card init
            spi_cs    <= 1'b0;
            spi_start <= 1'b0;
            spi_tx    <= 8'hFF;
            pend      <= 1'b0;
            pend_len  <= {(AW+1){1'b0}};
            com_rx_valid <= 1'b0;
            com_rx_data  <= 8'h00;
            ctx_n     <= 6'd0;
            crx_k     <= {(AW+1){1'b0}};
        end else begin
            spi_start    <= 1'b0;
            com_rx_valid <= 1'b0;
            if (frame_ok && state != B_IDLE) begin
                pend     <= 1'b1;
                pend_len <= frame_len;
            end
            // Baud trial: a good frame at the new rate commits it; silence reverts it.
            if (trial) begin
                if (frame_ok) begin
                    div_ok <= div;
                    trial  <= 1'b0;
                end else if (!trial_cnt[TRIAL_LOG2])
                    trial_cnt <= trial_cnt + 1'b1;
                else if (state == B_IDLE && tx_idle && !uart_busy) begin
                    div   <= div_ok;
                    trial <= 1'b0;
                end
            end

            case (state)
                B_IDLE:
                    if (frame_ok || pend) begin
                        plen  <= (frame_ok ? frame_len : pend_len) - 2'd2;
                        pend  <= 1'b0;
                        ld_i  <= 4'd0;
                        ld_n  <= 4'd0;
                        ld_v1 <= 1'b0;
                        ld_v2 <= 1'b0;
                        state <= B_LOAD;
                    end else if (eth_tx_req) begin
                        state <= B_ETX_HDR;
                    end else if (com_tx_valid) begin
                        ctx_n <= 6'd0;
                        state <= B_CTX_HDR;
                    end

                // Read the first HDR_BYTES bytes of the buffer into hdr (2-cycle RAM latency).
                B_LOAD: begin
                    if (ld_i != HDR_BYTES) begin
                        buf_raddr <= ld_i;
                        ld_i      <= ld_i + 4'd1;
                        ld_v1     <= 1'b1;
                    end else
                        ld_v1 <= 1'b0;
                    ld_v2 <= ld_v1;
                    if (ld_v2) begin
                        hdr  <= {hdr[8*HDR_BYTES-9:0], buf_rdata};
                        ld_n <= ld_n + 4'd1;
                        if (ld_n == HDR_BYTES - 1)
                            state <= B_DECODE;
                    end
                end

                B_DECODE: begin
                    r_op  <= h_op;
                    r_tag <= h_tag;
                    if (h_chan == 8'd1) begin
                        crx_k <= 1;                 // COM1 bytes start after the channel byte
                        state <= B_CRX;
                    end else if (h_chan != 8'd0)
                        state <= B_IDLE;            // channel 2 goes to the NIC from link_rx (dec_*); 3: none
                    else case (h_op)
                        OP_PING:
                            if (plen != 3) respond(ST_BADLEN, 1'b1, B_IDLE);
                            else begin
                                body_i <= 4'd0;
                                respond(ST_OK, 1'b0, B_PING);
                            end
                        OP_READ:
                            if (plen != 9) respond(ST_BADLEN, 1'b1, B_IDLE);
                            else if (!mready && arg32a[31:24] == 8'd0) respond(ST_NOTREADY, 1'b1, B_IDLE);
                            else begin
                                m_addr  <= arg32a;
                                rd_left <= arg16b;
                                respond(ST_OK, arg16b == 16'd0, (arg16b == 16'd0) ? B_IDLE : B_RD_REQ);
                            end
                        OP_WRITE:
                            if (plen < 7) respond(ST_BADLEN, 1'b1, B_IDLE);
                            else if (!mready && arg32a[31:24] == 8'd0) respond(ST_NOTREADY, 1'b1, B_IDLE);
                            else begin
                                m_addr <= arg32a;
                                wr_k   <= 7;
                                state  <= B_WR_NEXT;
                            end
                        OP_MEMTEST:
                            if (plen != 13) respond(ST_BADLEN, 1'b1, B_IDLE);
                            else if (!mready) respond(ST_NOTREADY, 1'b1, B_IDLE);
                            else begin
                                mt_start  <= arg32a[23:0];
                                mt_addr   <= arg32a[23:0];
                                mt_count  <= arg32b;
                                mt_left   <= arg32b;
                                mt_seed   <= (arg16c == 16'd0) ? 16'hACE1 : arg16c;
                                lfsr      <= (arg16c == 16'd0) ? 16'hACE1 : arg16c;
                                mt_errors <= 32'd0;
                                mt_first  <= 24'd0;
                                mt_exp    <= 16'd0;
                                mt_got    <= 16'd0;
                                state     <= B_MT_FILL;
                            end
                        OP_BAUD:
                            if (plen != 5) respond(ST_BADLEN, 1'b1, B_IDLE);
                            else if (arg16a < 16'd16) respond(ST_BADARG, 1'b1, B_IDLE);
                            else begin
                                div_new <= arg16a;
                                respond(ST_OK, 1'b1, B_BAUD);
                            end
                        // SPI: flags (bit 0 CS during, bit 1 CS after, bit 2 skip mode),
                        // skip value, clock divider, count (2), then tx bytes (padded with FF).
                        OP_SPI:
                            if (plen < 8) respond(ST_BADLEN, 1'b1, B_IDLE);
                            else if (sp_a_div == 8'd0 || (sp_a_flags[2] && sp_a_count == 16'd0))
                                respond(ST_BADARG, 1'b1, B_IDLE);
                            else begin
                                sp_flags   <= sp_a_flags;
                                sp_skipval <= sp_a_skip;
                                spi_div    <= sp_a_div;
                                spi_cs     <= sp_a_flags[0];
                                sp_count   <= sp_a_count;
                                sp_ntx     <= plen - 4'd8;
                                sp_k       <= 16'd0;
                                sp_tries   <= 16'd0;
                                if (sp_a_flags[2])
                                    state <= B_SP_SKIP;
                                else
                                    respond(ST_OK, sp_a_count == 16'd0, B_SP_NEXT);
                            end
                        default:
                            respond(ST_BADOP, 1'b1, B_IDLE);
                    endcase
                end

                B_HDR:
                    if (fire) begin
                        hdr_i <= hdr_i + 2'd1;
                        if (hdr_i == 2'd3)
                            state <= after_hdr;
                    end

                B_PING:
                    if (fire) begin
                        body_i <= body_i + 4'd1;
                        if (body_i == 4'd12)
                            state <= B_IDLE;
                    end

                // ---- READ: one SDRAM word per byte (the link is the bottleneck anyway)
                B_RD_REQ: begin
                    mreq   <= 1'b1;
                    mwe    <= 1'b0;
                    mspace <= m_addr[31:24];
                    maddr  <= m_addr[24:1];
                    mbe    <= m_addr[0] ? 2'b10 : 2'b01;    // which byte is wanted (side effects)
                    state <= B_RD_WAIT;
                end
                B_RD_WAIT:
                    if (mack) begin
                        mreq  <= 1'b0;
                        rword <= mrdata;
                        state <= B_RD_SEND;
                    end
                B_RD_SEND:
                    if (fire) begin
                        m_addr  <= m_addr + 32'd1;
                        rd_left <= rd_left - 16'd1;
                        state   <= (rd_left == 16'd1) ? B_IDLE : B_RD_REQ;
                    end

                // ---- WRITE: buffer bytes 7..plen-1, one masked SDRAM write each
                B_WR_NEXT:
                    if (wr_k == plen)
                        respond(ST_OK, 1'b1, B_IDLE);
                    else begin
                        buf_raddr <= wr_k[AW-1:0];
                        state     <= B_WR_F1;
                    end
                B_WR_F1:
                    state <= B_WR_F2;
                B_WR_F2: begin
                    mreq   <= 1'b1;
                    mwe    <= 1'b1;
                    mspace <= m_addr[31:24];
                    maddr  <= m_addr[24:1];
                    mwdata <= {buf_rdata, buf_rdata};
                    mbe    <= m_addr[0] ? 2'b10 : 2'b01;
                    state  <= B_WR_WAIT;
                end
                B_WR_WAIT:
                    if (mack) begin
                        mreq   <= 1'b0;
                        m_addr <= m_addr + 32'd1;
                        wr_k   <= wr_k + 1'b1;
                        state  <= B_WR_NEXT;
                    end

                // ---- MEMTEST: fill [start, start+count) with an LFSR sequence, then verify
                B_MT_FILL:
                    if (mt_left == 32'd0) begin
                        mt_addr <= mt_start;
                        mt_left <= mt_count;
                        lfsr    <= mt_seed;
                        state   <= B_MT_VER;
                    end else begin
                        mreq   <= 1'b1;
                        mwe    <= 1'b1;
                        mspace <= 8'd0;
                        maddr  <= mt_addr;
                        mwdata <= lfsr;
                        mbe    <= 2'b11;
                        state  <= B_MT_FW;
                    end
                B_MT_FW:
                    if (mack) begin
                        mreq    <= 1'b0;
                        lfsr    <= lfsr_next;
                        mt_addr <= mt_addr + 24'd1;
                        mt_left <= mt_left - 32'd1;
                        state   <= B_MT_FILL;
                    end
                B_MT_VER:
                    if (mt_left == 32'd0) begin
                        body_i <= 4'd0;
                        respond(ST_OK, 1'b0, B_MT_BODY);
                    end else begin
                        mreq   <= 1'b1;
                        mwe    <= 1'b0;
                        mspace <= 8'd0;
                        maddr  <= mt_addr;
                        state <= B_MT_VW;
                    end
                B_MT_VW:
                    if (mack) begin
                        mreq <= 1'b0;
                        if (mrdata != lfsr) begin
                            mt_errors <= mt_errors + 32'd1;
                            if (mt_errors == 32'd0) begin
                                mt_first <= mt_addr;
                                mt_exp   <= lfsr;
                                mt_got   <= mrdata;
                            end
                        end
                        lfsr    <= lfsr_next;
                        mt_addr <= mt_addr + 24'd1;
                        mt_left <= mt_left - 32'd1;
                        state   <= B_MT_VER;
                    end
                B_MT_BODY:
                    if (fire) begin
                        body_i <= body_i + 4'd1;
                        if (body_i == 4'd11)
                            state <= B_IDLE;
                    end

                // ---- SPI. Skip mode clocks FF out until a byte != skip value arrives (65535
                // tries), answers, then streams that byte and count-1 more. Otherwise byte k
                // sends request byte 8+k (or FF past the end) and streams what came back.
                B_SP_SKIP:
                    if (!spi_busy && !spi_start) begin
                        spi_tx    <= 8'hFF;
                        spi_start <= 1'b1;
                        state     <= B_SP_SKW;
                    end
                B_SP_SKW:
                    if (spi_done) begin
                        if (spi_rx != sp_skipval) begin
                            sp_rbyte <= spi_rx;
                            respond(ST_OK, 1'b0, B_SP_SEND);
                        end else if (sp_tries == 16'hFFFF) begin
                            spi_cs <= sp_flags[1];
                            respond(ST_TIMEOUT, 1'b1, B_IDLE);
                        end else begin
                            sp_tries <= sp_tries + 16'd1;
                            state    <= B_SP_SKIP;
                        end
                    end
                B_SP_NEXT:
                    if (sp_k == sp_count) begin
                        spi_cs <= sp_flags[1];
                        state  <= B_IDLE;
                    end else if (sp_k < sp_ntx) begin
                        buf_raddr <= sp_k[AW-1:0] + 4'd8;
                        state     <= B_SP_F1;
                    end else begin
                        spi_tx <= 8'hFF;
                        state  <= B_SP_F2;
                    end
                B_SP_F1: begin
                    state <= B_SP_F2;
                end
                B_SP_F2:
                    if (!spi_busy && !spi_start) begin
                        if (sp_k < sp_ntx)
                            spi_tx <= buf_rdata;
                        spi_start <= 1'b1;
                        state     <= B_SP_WAIT;
                    end
                B_SP_WAIT:
                    if (spi_done) begin
                        sp_rbyte <= spi_rx;
                        state    <= B_SP_SEND;
                    end
                B_SP_SEND:
                    if (fire) begin
                        sp_k <= sp_k + 16'd1;
                        if (sp_k == sp_count - 16'd1) begin
                            spi_cs <= sp_flags[1];
                            state  <= B_IDLE;
                        end else
                            state <= B_SP_NEXT;
                    end

                // ---- channel 1 in: request bytes 1..plen-1 to the UART receive FIFO
                B_CRX:
                    if (crx_k == plen)
                        state <= B_IDLE;
                    else begin
                        buf_raddr <= crx_k[AW-1:0];
                        state     <= B_CRX_F1;
                    end
                B_CRX_F1:
                    state <= B_CRX_F2;
                B_CRX_F2:
                    if (com_rx_ready && !com_rx_valid) begin
                        com_rx_valid <= 1'b1;
                        com_rx_data  <= buf_rdata;
                        crx_k        <= crx_k + 1'b1;
                        state        <= B_CRX;
                    end

                // ---- channel 1 out: one frame of up to 32 UART bytes
                B_ETX_HDR:
                    if (fire)
                        state <= B_ETX;
                B_ETX:
                    if (fire && tx_last)
                        state <= B_IDLE;
                B_CTX_HDR:
                    if (fire)
                        state <= B_CTX;
                B_CTX:
                    if (fire) begin
                        ctx_n <= ctx_n + 6'd1;
                        if (tx_last)
                            state <= B_IDLE;
                    end

                // ---- BAUD: switch once the answer has left the UART
                B_BAUD:
                    if (tx_idle && !uart_busy) begin
                        div       <= div_new;
                        trial     <= 1'b1;
                        trial_cnt <= {(TRIAL_LOG2+1){1'b0}};
                        state     <= B_IDLE;
                    end

                default:
                    state <= B_IDLE;
            endcase
        end
    end
endmodule
