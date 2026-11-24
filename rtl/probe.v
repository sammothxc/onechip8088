// M1 probe bitstream (no CPU yet): debug bridge, SDRAM controller, CGA text video, SD over SPI,
// PS/2 keyboard capture, LEDs / DIP switches / POST code.
//
//   ESP-01S <-> UART <-> link_rx/link_tx (SLIP + CRC) <-> bridge -+-> sdram <-> 32 MB SDRAM
//                                                                 +-> VRAM, video registers
//                                              VRAM -> cga_text (64.43 MHz) -> LCD
//
// Bridge address spaces (byte 3 of the address): 0 = SDRAM, 1 = VRAM (4 KB, mirrored),
// 2 = video registers, 3 = board registers (docs/link-protocol.md). Other spaces read as FF and
// ignore writes.
//
// The host side is host/ocb.py; the protocol is in docs/link-protocol.md. The ESP pins are the
// ones linktest found on hardware: 236 = FPGA TX, 237 = FPGA RX.
//
// LEDs (active high; physical labels count from 1). LED mode 0 (the default) shows status:
//   LED1  SDRAM initialized        LED2  frame received (65 ms window)
//   LED3  frame sent (65 ms)       LED4  sticky: bad frame (CRC, overrun) since reset
//   LED5  baud trial in progress   LED6  keystroke (65 ms)
// Mode 1 shows the POST code, mode 2 a host-written value. LED9 is always the heartbeat.
module probe (
    input  wire        clk_21m,             // PIN_28
    input  wire        fnr_n,               // PIN_153, FN+R
    output wire        esp_txd,             // PIN_236 -> ESP RXD
    input  wire        esp_rxd,             // PIN_237 <- ESP TXD
    output wire [7:0]  led,
    output wire        led9,

    output wire [5:0]  vga_r,
    output wire [5:0]  vga_g,
    output wire [5:0]  vga_b,
    output wire        vga_hs,
    output wire        vga_vs,

    output wire        sd_clk,              // PIN_63
    output wire        sd_mosi,             // PIN_64 (CMD)
    input  wire        sd_miso,             // PIN_62 (DAT0)
    output wire        sd_cs_n,             // PIN_65 (DAT3)

    input  wire        ps2_clk,             // PIN_68, from the keyboard MCU
    input  wire        ps2_data,            // PIN_67
    input  wire [7:0]  dip,                 // PIN_53..60; physical SW1 = dip[0]

    output wire        sdram_clk,           // PIN_38 (PLL e0)
    output wire        sdram_cke,
    output wire        sdram_cs_n,
    output wire        sdram_ras_n,
    output wire        sdram_cas_n,
    output wire        sdram_we_n,
    output wire [1:0]  sdram_ba,
    output wire [12:0] sdram_a,
    output wire        sdram_ldqm,
    output wire        sdram_udqm,
    inout  wire [15:0] sdram_dq
);
    localparam AW = 9;                      // 512-byte frame buffer, one M4K

    // ---------------------------------------------------------------- clock and reset
    wire clk;                               // 42.95 MHz system
    wire pclk;                              // 64.43 MHz pixel
    wire pll_locked;

    sys_pll #(
        .MULT        (2),
        .C1_USED     ("PORT_USED"),
        .C1_MULT     (3),
        .E0_USED     ("PORT_USED"),
        .E0_PHASE_PS ("11640")              // 180 degrees: SDRAM samples mid-cycle
    ) pll (
        .inclk0 (clk_21m),
        .c0     (clk),
        .c1     (pclk),
        .e0     (sdram_clk),
        .locked (pll_locked)
    );

    wire      arst_n = pll_locked & fnr_n;
    reg [1:0] rst_pipe;
    always @(posedge clk or negedge arst_n) begin
        if (!arst_n)
            rst_pipe <= 2'b11;
        else
            rst_pipe <= {rst_pipe[0], 1'b0};
    end
    wire rst = rst_pipe[1];

    reg [1:0] prst_pipe;
    always @(posedge pclk or negedge arst_n) begin
        if (!arst_n)
            prst_pipe <= 2'b11;
        else
            prst_pipe <= {prst_pipe[0], 1'b0};
    end
    wire prst = prst_pipe[1];

    // ---------------------------------------------------------------- UART
    wire [15:0] div;
    wire [7:0]  rx_data;
    wire        rx_valid;
    wire        rx_ferr;

    uart_rx urx (
        .clk   (clk),
        .rst   (rst),
        .div   (div),
        .rxd   (esp_rxd),
        .data  (rx_data),
        .valid (rx_valid),
        .ferr  (rx_ferr)
    );

    wire       ut_valid, ut_ready, ut_busy;
    wire [7:0] ut_data;

    uart_tx utx (
        .clk      (clk),
        .rst      (rst),
        .div      (div),
        .in_data  (ut_data),
        .in_valid (ut_valid),
        .in_ready (ut_ready),
        .txd      (esp_txd),
        .busy     (ut_busy)
    );

    // ---------------------------------------------------------------- link and frame buffer
    wire          busy;
    wire          buf_we;
    wire [AW-1:0] buf_waddr, buf_raddr;
    wire [7:0]    buf_wdata;
    reg  [7:0]    buf_rdata;
    wire          frame_ok, frame_bad;
    wire [AW:0]   frame_len;

    link_rx #(.AW(AW)) lrx (
        .clk       (clk),
        .rst       (rst),
        .in_valid  (rx_valid),
        .in_data   (rx_data),
        .busy      (busy),
        .buf_we    (buf_we),
        .buf_waddr (buf_waddr),
        .buf_wdata (buf_wdata),
        .frame_ok  (frame_ok),
        .frame_bad (frame_bad),
        .frame_len (frame_len)
    );

    reg [7:0] frame_buf [0:(1<<AW)-1];
    always @(posedge clk) begin
        if (buf_we)
            frame_buf[buf_waddr] <= buf_wdata;
        buf_rdata <= frame_buf[buf_raddr];
    end

    wire       tx_valid, tx_last, tx_ready, tx_idle;
    wire [7:0] tx_data;

    link_tx ltx (
        .clk       (clk),
        .rst       (rst),
        .in_valid  (tx_valid),
        .in_data   (tx_data),
        .in_last   (tx_last),
        .in_ready  (tx_ready),
        .out_valid (ut_valid),
        .out_data  (ut_data),
        .out_ready (ut_ready),
        .idle      (tx_idle)
    );

    // ---------------------------------------------------------------- bridge and SDRAM
    wire        mreq, mwe, mack, mready, trial;
    wire [7:0]  mspace;
    wire [23:0] maddr;
    wire [15:0] mwdata, mrdata;
    wire [1:0]  mbe;
    wire        sd_ack;
    wire [15:0] sd_rdata;
    wire        sel_sd = (mspace == 8'd0);

    wire [7:0] spi_div, spi_tx, spi_rx;
    wire       spi_cs, spi_start, spi_done, spi_busy;

    spi_master spi (
        .clk     (clk),
        .rst_n   (~rst),
        .clk_div (spi_div),
        .start   (spi_start),
        .tx      (spi_tx),
        .rx      (spi_rx),
        .busy    (spi_busy),
        .done    (spi_done),
        .sclk    (sd_clk),
        .mosi    (sd_mosi),
        .miso    (sd_miso)
    );
    assign sd_cs_n = ~spi_cs;

    bridge #(.AW(AW)) br (
        .clk       (clk),
        .rst       (rst),
        .frame_ok  (frame_ok),
        .frame_len (frame_len),
        .busy      (busy),
        .buf_raddr (buf_raddr),
        .buf_rdata (buf_rdata),
        .tx_valid  (tx_valid),
        .tx_data   (tx_data),
        .tx_last   (tx_last),
        .tx_ready  (tx_ready),
        .tx_idle   (tx_idle),
        .uart_busy (ut_busy),
        .div       (div),
        .trial     (trial),
        .mreq      (mreq),
        .mwe       (mwe),
        .mspace    (mspace),
        .maddr     (maddr),
        .mwdata    (mwdata),
        .mbe       (mbe),
        .mack      (mack),
        .mrdata    (mrdata),
        .mready    (mready),
        .spi_div   (spi_div),
        .spi_cs    (spi_cs),
        .spi_start (spi_start),
        .spi_tx    (spi_tx),
        .spi_rx    (spi_rx),
        .spi_done  (spi_done),
        .spi_busy  (spi_busy),
        .com_tx_valid (1'b0),
        .com_tx_data  (8'h00),
        .com_tx_n     (5'd0),
        .com_tx_pop   (),
        .com_rx_valid (),
        .com_rx_data  (),
        .com_rx_ready (1'b1)
    );

    sdram mem (
        .clk         (clk),
        .rst         (rst),
        .req         (mreq && sel_sd),
        .we          (mwe),
        .addr        (maddr),
        .wdata       (mwdata),
        .be          (mbe),
        .burst       (1'b0),
        .ack         (sd_ack),
        .rvalid      (),
        .rword       (),
        .rdata       (sd_rdata),
        .ready       (mready),
        .sdram_cke   (sdram_cke),
        .sdram_cs_n  (sdram_cs_n),
        .sdram_ras_n (sdram_ras_n),
        .sdram_cas_n (sdram_cas_n),
        .sdram_we_n  (sdram_we_n),
        .sdram_ba    (sdram_ba),
        .sdram_a     (sdram_a),
        .sdram_dqm   ({sdram_udqm, sdram_ldqm}),
        .sdram_dq    (sdram_dq)
    );

    // ---------------------------------------------------------------- VRAM and video registers
    // A local responder for the non-SDRAM spaces: one cycle to access, then ack.
    reg         l_busy, l_ack;
    reg  [15:0] l_rdata;
    wire        l_go    = mreq && !sel_sd && !l_busy && !l_ack;
    wire [15:0] vram_a_q;
    wire [10:0] vram_b_addr;
    wire [15:0] vram_b_q;

    vram vr (
        .clka  (clk),
        .addra (maddr[10:0]),
        .dina  (mwdata),
        .wea   ((l_go && mwe && mspace == 8'd1) ? mbe : 2'b00),
        .douta (vram_a_q),
        .clkb  (pclk),
        .addrb (vram_b_addr),
        .doutb (vram_b_q)
    );

    // ---- keyboard: PS/2 receiver into a 16-byte FIFO (registers, not a block RAM)
    wire [7:0] kb_byte;
    wire       kb_valid;

    ps2_rx kbd (
        .clk          (clk),
        .rst_n        (~rst),
        .ps2_clk_raw  (ps2_clk),
        .ps2_data_raw (ps2_data),
        .data         (kb_byte),
        .data_valid   (kb_valid)
    );

    (* ramstyle = "logic" *) reg [7:0] kb_mem [0:15];    // 16 bytes: not worth an M4K
    reg [3:0] kb_w, kb_r;
    reg [4:0] kb_n;
    reg [7:0] kb_drops;
    reg [8:0] kb_hold;                      // {valid, byte} of the last pop
    wire      kb_pop = l_go && !mwe && mspace == 8'd3 && maddr[7] && mbe[0];

    // ---- board registers (space 3), byte offsets:
    //   0 LED value (mode 2)   1 LED mode: 0 status, 1 POST code, 2 LED value
    //   2 DIP switches (read)  3 POST code (port 80h later; host-writable for now)
    //   4 keyboard bytes waiting (read)   5 keyboard bytes dropped, FIFO full (write clears)
    //   0x100+ even: pop a keyboard byte; the odd byte after it: 1 if that pop was valid
    reg [7:0] led_val, post;
    reg [1:0] led_mode;
    reg [7:0] dip_s0, dip_s;
    always @(posedge clk) begin
        dip_s0 <= dip;
        dip_s  <= dip_s0;
    end
    reg [15:0] b_rd;
    always @* begin
        if (maddr[7])
            b_rd = {7'd0, kb_hold[8], kb_hold[7:0]};
        else case (maddr[1:0])
            2'd0: b_rd = {6'd0, led_mode, led_val};
            2'd1: b_rd = {post, dip_s};
            2'd2: b_rd = {kb_drops, 3'd0, kb_n};
            default: b_rd = 16'h0000;
        endcase
    end

    always @(posedge clk) begin
        if (rst) begin
            kb_w     <= 4'd0;
            kb_r     <= 4'd0;
            kb_n     <= 5'd0;
            kb_drops <= 8'd0;
            kb_hold  <= 9'd0;
            led_val  <= 8'd0;
            led_mode <= 2'd0;
            post     <= 8'd0;
        end else begin
            if (kb_pop)
                kb_hold <= (kb_n != 5'd0) ? {1'b1, kb_mem[kb_r]} : 9'd0;
            if (kb_valid && kb_n != 5'd16) begin
                kb_mem[kb_w] <= kb_byte;
                kb_w <= kb_w + 4'd1;
            end else if (kb_valid)
                kb_drops <= kb_drops + 8'd1;
            if (kb_pop && kb_n != 5'd0)
                kb_r <= kb_r + 4'd1;
            case ({kb_valid && kb_n != 5'd16, kb_pop && kb_n != 5'd0})
                2'b10: kb_n <= kb_n + 5'd1;
                2'b01: kb_n <= kb_n - 5'd1;
                default: ;
            endcase
            if (l_go && mwe && mspace == 8'd3 && !maddr[7]) case (maddr[1:0])
                2'd0: begin
                    if (mbe[0]) led_val  <= mwdata[7:0];
                    if (mbe[1]) led_mode <= mwdata[9:8];
                end
                2'd1: if (mbe[1]) post <= mwdata[15:8];
                2'd2: if (mbe[1]) kb_drops <= 8'd0;
                default: ;
            endcase
        end
    end

    // Video registers (space 2), byte offsets:
    //   0-1 start cell (11 bits)          2-3 cursor cell (11 bits)
    //   4   cursor first line (0-15), bit 5 = cursor off    5   cursor last line (0-15)
    //   6   bit 0 = attribute blink (else bright background), bit 1 = video on
    reg [10:0] v_start, v_cursor;
    reg [5:0]  v_cs;
    reg [3:0]  v_ce;
    reg [1:0]  v_ctl;
    reg [15:0] v_rd;
    always @* begin
        case (maddr[1:0])
            2'd0: v_rd = {5'd0, v_start};
            2'd1: v_rd = {5'd0, v_cursor};
            2'd2: v_rd = {4'd0, v_ce, 2'b00, v_cs};
            default: v_rd = {14'd0, v_ctl};
        endcase
    end

    always @(posedge clk) begin
        l_ack <= 1'b0;
        if (rst) begin
            l_busy   <= 1'b0;
            v_start  <= 11'd0;
            v_cursor <= 11'h7FF;                // off-screen until someone sets it
            v_cs     <= 6'd14;
            v_ce     <= 4'd15;
            v_ctl    <= 2'b11;
        end else if (l_go) begin
            l_busy <= 1'b1;
            if (mwe && mspace == 8'd2) case (maddr[1:0])
                2'd0: begin
                    if (mbe[0]) v_start[7:0]   <= mwdata[7:0];
                    if (mbe[1]) v_start[10:8]  <= mwdata[10:8];
                end
                2'd1: begin
                    if (mbe[0]) v_cursor[7:0]  <= mwdata[7:0];
                    if (mbe[1]) v_cursor[10:8] <= mwdata[10:8];
                end
                2'd2: begin
                    if (mbe[0]) v_cs <= mwdata[5:0];
                    if (mbe[1]) v_ce <= mwdata[11:8];
                end
                default:
                    if (mbe[0]) v_ctl <= mwdata[1:0];
            endcase
        end else if (l_busy) begin              // VRAM read data is valid now
            l_busy  <= 1'b0;
            l_ack   <= 1'b1;
            l_rdata <= (mspace == 8'd1) ? vram_a_q :
                       (mspace == 8'd2) ? v_rd :
                       (mspace == 8'd3) ? b_rd : 16'hFFFF;
        end
    end

    assign mack   = sd_ack | l_ack;
    assign mrdata = l_ack ? l_rdata : sd_rdata;

    cga_text_vram vid (
        .pclk          (pclk),
        .prst          (prst),
        .reg_start     (v_start),
        .reg_cursor    (v_cursor),
        .reg_cur_start ({v_cs[5], v_cs[3:0]}),
        .reg_cur_end   (v_ce),
        .reg_blink     (v_ctl[0]),
        .reg_enable    (v_ctl[1]),
        .vram_addr     (vram_b_addr),
        .vram_data     (vram_b_q),
        .r             (vga_r),
        .g             (vga_g),
        .b             (vga_b),
        .hsync         (vga_hs),
        .vsync         (vga_vs)
    );

    // ---------------------------------------------------------------- LEDs
    reg [25:0] beat;
    reg        rx_seen, tx_seen, rx_led, tx_led, bad_seen, kb_seen, kb_led;
    always @(posedge clk) begin
        if (rst) begin
            beat     <= 26'd0;
            rx_seen  <= 1'b0;
            tx_seen  <= 1'b0;
            rx_led   <= 1'b0;
            tx_led   <= 1'b0;
            bad_seen <= 1'b0;
            kb_seen  <= 1'b0;
            kb_led   <= 1'b0;
        end else begin
            if (kb_valid)
                kb_seen <= 1'b1;
            beat <= beat + 26'd1;
            if (frame_ok)
                rx_seen <= 1'b1;
            if (tx_last && tx_valid && tx_ready)
                tx_seen <= 1'b1;
            if (frame_bad)
                bad_seen <= 1'b1;
            if (&beat[21:0]) begin
                rx_led  <= rx_seen;
                tx_led  <= tx_seen;
                rx_seen <= 1'b0;
                tx_seen <= 1'b0;
                kb_led  <= kb_seen;
                kb_seen <= 1'b0;
            end
        end
    end

    wire [7:0] status_leds = {2'b00, kb_led, trial, bad_seen, tx_led, rx_led, mready};
    assign led  = (led_mode == 2'd1) ? post :
                  (led_mode == 2'd2) ? led_val : status_leds;
    assign led9 = beat[25];
endmodule
