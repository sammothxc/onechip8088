// M1 probe bitstream, step 1: the debug bridge and the SDRAM controller, no CPU yet.
//
//   ESP-01S <-> UART <-> link_rx/link_tx (SLIP + CRC) <-> bridge <-> sdram <-> 32 MB SDRAM
//
// The host side is host/ocb.py; the protocol is in docs/link-protocol.md. The ESP pins are the
// ones linktest found on hardware: 236 = FPGA TX, 237 = FPGA RX.
//
// LEDs (active high; physical labels count from 1):
//   LED1  SDRAM initialized        LED2  frame received (65 ms window)
//   LED3  frame sent (65 ms)       LED4  sticky: bad frame (CRC, overrun) since reset
//   LED5  baud trial in progress   LED9  heartbeat
module probe (
    input  wire        clk_21m,             // PIN_28
    input  wire        fnr_n,               // PIN_153, FN+R
    output wire        esp_txd,             // PIN_236 -> ESP RXD
    input  wire        esp_rxd,             // PIN_237 <- ESP TXD
    output wire [7:0]  led,
    output wire        led9,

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
    wire clk;
    wire pll_locked;

    sys_pll #(
        .MULT        (2),                   // 42.95 MHz
        .E0_USED     ("PORT_USED"),
        .E0_PHASE_PS ("11640")              // 180 degrees: SDRAM samples mid-cycle
    ) pll (
        .inclk0 (clk_21m),
        .c0     (clk),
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
    wire [23:0] maddr;
    wire [15:0] mwdata, mrdata;
    wire [1:0]  mbe;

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
        .maddr     (maddr),
        .mwdata    (mwdata),
        .mbe       (mbe),
        .mack      (mack),
        .mrdata    (mrdata),
        .mready    (mready)
    );

    sdram mem (
        .clk         (clk),
        .rst         (rst),
        .req         (mreq),
        .we          (mwe),
        .addr        (maddr),
        .wdata       (mwdata),
        .be          (mbe),
        .ack         (mack),
        .rdata       (mrdata),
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

    // ---------------------------------------------------------------- LEDs
    reg [25:0] beat;
    reg        rx_seen, tx_seen, rx_led, tx_led, bad_seen;
    always @(posedge clk) begin
        if (rst) begin
            beat     <= 26'd0;
            rx_seen  <= 1'b0;
            tx_seen  <= 1'b0;
            rx_led   <= 1'b0;
            tx_led   <= 1'b0;
            bad_seen <= 1'b0;
        end else begin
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
            end
        end
    end

    assign led  = {3'b000, trial, bad_seen, tx_led, rx_led, mready};
    assign led9 = beat[25];
endmodule
