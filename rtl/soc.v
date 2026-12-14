// onechip8088 SoC: the M1 probe (debug bridge, SDRAM, CGA text video, SD/SPI, PS/2 capture,
// LEDs/DIP) plus the PC/XT (xt_core: MCL86 + chipset), sharing memory through an arbiter.
//
//   host <-Wi-Fi-> ESP <-UART-> link (SLIP/CRC) <-> bridge -+-> arbiter -+-> sdram -> 32 MB SDRAM
//                                     channel 1 = COM1      |            |   (text memory at B8000)
//                                                 xt_core --+            +-> boot ROM, video and
//                                        video row fetcher -+                board registers
//   keyboard MCU -> ps2_rx -> kbd_xlat (set 2 -> 1) -> PPI
//   SDRAM B8000 -> row fetcher -> line buffer -> cga_text (80x25, 128x48 or 640x200) -> LCD
//
// Two ways to start the PC:
//   standalone: at power-up the CPU starts by itself (once SDRAM is ready) in the 1 KB boot ROM,
//     overlaid on FFC00-FFFFF (fw/sdboot.asm). It loads the BIOS and the SD disk ROM from the SD
//     card's MBR gap, switches the overlay off (port 2C3h) and jumps to the BIOS.
//   from the host: ocb.py boot holds the CPU (board register 8), loads the BIOS and the
//     link-disk ROM itself, clears the overlay and releases it; then it serves link-disk
//     requests (board registers 10h-1Bh).
// While the CPU runs, the video takes its CRTC state; while it's held, the bridge's video
// registers (space 2). COM1 is link channel 1. The CPU owns the SD card's SPI bus while it runs
// (ports 2C0h-2C3h); the bridge's SPI operation is for when it's held.
//
// LEDs (physical labels count from 1): LED1 Caps Lock, LED2 disk activity; the rest stay off.
`ifndef BOOTROM_HEX
`define BOOTROM_HEX "../../rtl/bootrom/sdboot.hex"
`endif

module soc #(
    parameter SDRAM_INIT = 16384,        // SDRAM power-up wait in clocks (simulation shortens it)
    parameter [15:0] LINK_DIV = 16'd21   // link UART at power-up: 42.95 MHz / 21 = 2.045 Mbaud,
                                         // the ESP's rate (it routes the 8088's network)
) (
    input  wire        clk_21m,             // PIN_28
    input  wire        fnr_n,               // PIN_153, FN+R
    output wire        esp_txd,             // PIN_236
    input  wire        esp_rxd,             // PIN_237
    output wire [7:0]  led,
    output wire        led9,

    output wire [5:0]  vga_r,
    output wire [5:0]  vga_g,
    output wire [5:0]  vga_b,
    output wire        vga_hs,
    output wire        vga_vs,

    output wire        sd_clk,
    output wire        sd_mosi,
    input  wire        sd_miso,
    output wire        sd_cs_n,

    input  wire        ps2_clk,
    input  wire        ps2_data,
    input  wire [7:0]  dip,

    output wire [5:0]  dac_l,               // audio: PC speaker on both channels
    output wire [5:0]  dac_r,

    output wire        sdram_clk,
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
    localparam AW = 9;

    // ---------------------------------------------------------------- clocks and resets
    wire clk, pclk, pll_locked;

    sys_pll #(
        .MULT        (2),
        .C1_USED     ("PORT_USED"),
        .C1_MULT     (3),
        .E0_USED     ("PORT_USED"),
        .E0_PHASE_PS ("11640")
    ) pll (
        .inclk0 (clk_21m),
        .c0     (clk),
        .c1     (pclk),
        .e0     (sdram_clk),
        .locked (pll_locked)
    );

    wire      arst_n = pll_locked & fnr_n;
    reg [1:0] rst_pipe;
    always @(posedge clk or negedge arst_n)
        if (!arst_n) rst_pipe <= 2'b11;
        else         rst_pipe <= {rst_pipe[0], 1'b0};
    wire rst = rst_pipe[1];

    reg [1:0] prst_pipe;
    always @(posedge pclk or negedge arst_n)
        if (!arst_n) prst_pipe <= 2'b11;
        else         prst_pipe <= {prst_pipe[0], 1'b0};
    wire prst = prst_pipe[1];

    reg        cpu_run, cpu_turbo, boot_overlay;
    reg [7:0]  cpu_ccdiv;
    wire       mready;
    wire       cpu_rst = rst || !cpu_run || !mready;

    // 1.193182 MHz PIT tick: 42.95 MHz / 36
    reg [5:0] tdiv;
    reg       tick_pit;
    always @(posedge clk) begin
        tick_pit <= (tdiv == 6'd35);
        tdiv     <= (rst || tdiv == 6'd35) ? 6'd0 : tdiv + 6'd1;
    end

    // ---------------------------------------------------------------- link
    wire [15:0] div;
    wire [7:0]  rx_data;
    wire        rx_valid, rx_ferr;

    uart_rx urx (.clk (clk), .rst (rst), .div (div), .rxd (esp_rxd), .data (rx_data),
                 .valid (rx_valid), .ferr (rx_ferr));

    wire       ut_valid, ut_ready, ut_busy;
    wire [7:0] ut_data;

    uart_tx utx (.clk (clk), .rst (rst), .div (div), .in_data (ut_data), .in_valid (ut_valid),
                 .in_ready (ut_ready), .txd (esp_txd), .busy (ut_busy));

    wire          busy, buf_we, frame_ok, frame_bad;
    wire [AW-1:0] buf_waddr, buf_raddr;
    wire [7:0]    buf_wdata;
    reg  [7:0]    buf_rdata;
    wire [AW:0]   frame_len;

    link_rx #(.AW(AW), .MIN_LEN(4)) lrx (
        .clk (clk), .rst (rst), .in_valid (rx_valid), .in_data (rx_data), .busy (busy),
        .buf_we (buf_we), .buf_waddr (buf_waddr), .buf_wdata (buf_wdata),
        .frame_ok (frame_ok), .frame_bad (frame_bad), .frame_len (frame_len),
        .dec_valid (dec_valid), .dec_first (dec_first), .dec_data (dec_data),
        .fend (fend), .fend_good (fend_good)
    );
    wire       dec_valid, dec_first, fend, fend_good;
    wire [7:0] dec_data;

    reg [7:0] frame_buf [0:(1<<AW)-1];
    always @(posedge clk) begin
        if (buf_we) frame_buf[buf_waddr] <= buf_wdata;
        buf_rdata <= frame_buf[buf_raddr];
    end

    wire       tx_valid, tx_last, tx_ready, tx_idle;
    wire [7:0] tx_data;

    link_tx ltx (.clk (clk), .rst (rst), .in_valid (tx_valid), .in_data (tx_data),
                 .in_last (tx_last), .in_ready (tx_ready), .out_valid (ut_valid),
                 .out_data (ut_data), .out_ready (ut_ready), .idle (tx_idle));

    // ---------------------------------------------------------------- COM1 <-> channel 1
    wire       com_tx_valid, com_rx_ready, ctx_pop;
    wire [7:0] com_tx_data;
    wire       crx_valid;
    wire [7:0] crx_data;

    // host -> COM1: a 512-byte FIFO (one M4K) between the bridge and the UART's own 16 bytes, so
    // the bridge never stalls on a full UART (a stalled bridge drops the next link frame). The
    // host sends at most com_free bytes (board register 3) at a time: real flow control, which
    // SLIP needs.
    (* ramstyle = "M4K" *) reg [7:0] cq [0:511];
    reg  [8:0] cq_w, cq_r;
    reg  [9:0] cq_n;
    reg  [7:0] cq_q, cq_o;
    reg        cq_pend, cq_full;
    wire       u_rx_ready;
    wire       u_take   = cq_full && u_rx_ready;           // the UART takes cq_o this cycle
    wire       cq_rd    = !cq_full && !cq_pend && cq_n != 10'd0;
    assign     com_rx_ready = (cq_n < 10'd508);              // to the bridge (sampled a cycle early)
    wire [9:0] com_free = (cq_n < 10'd500) ? 10'd500 - cq_n : 10'd0;
    always @(posedge clk) begin
        if (rst) begin
            cq_w <= 9'd0; cq_r <= 9'd0; cq_n <= 10'd0; cq_pend <= 1'b0; cq_full <= 1'b0;
        end else begin
            if (crx_valid) begin
                cq[cq_w] <= crx_data;
                cq_w     <= cq_w + 9'd1;
            end
            cq_pend <= cq_rd;
            if (cq_rd) begin
                cq_q <= cq[cq_r];
                cq_r <= cq_r + 9'd1;
            end
            if (cq_pend) begin
                cq_o    <= cq_q;
                cq_full <= 1'b1;
            end else if (u_take)
                cq_full <= 1'b0;
            cq_n <= cq_n + (crx_valid ? 10'd1 : 10'd0) - (cq_rd ? 10'd1 : 10'd0);
        end
    end

    (* ramstyle = "logic" *) reg [7:0] ctxq [0:15] /* synthesis ramstyle = "logic" */;
    reg [3:0] ctx_w, ctx_r;
    reg [4:0] ctx_n;
    wire      ctx_push = com_tx_valid && ctx_n != 5'd16;
    always @(posedge clk) begin
        if (rst) begin
            ctx_w <= 4'd0; ctx_r <= 4'd0; ctx_n <= 5'd0;
        end else begin
            if (ctx_push) begin ctxq[ctx_w] <= com_tx_data; ctx_w <= ctx_w + 4'd1; end
            if (ctx_pop) ctx_r <= ctx_r + 4'd1;
            case ({ctx_push, ctx_pop})
                2'b10: ctx_n <= ctx_n + 5'd1;
                2'b01: ctx_n <= ctx_n - 5'd1;
                default: ;
            endcase
        end
    end

    // ---------------------------------------------------------------- bridge
    wire        b_mreq, b_mwe, b_mack, trial;
    wire [7:0]  b_mspace;
    wire [23:0] b_maddr;
    wire [15:0] b_mwdata;
    wire [1:0]  b_mbe;
    wire [7:0]  spi_div, spi_tx, spi_rx;
    wire        spi_cs, spi_start, spi_done, spi_busy;
    wire [15:0] mrdata;

    // SD card SPI: the CPU's port (2C0h-2C3h) while it runs, the bridge otherwise
    reg  [7:0]  cspi_div, cspi_tx;
    reg         cspi_cs, cspi_start;
    wire        own_cpu = cpu_run;
    wire        dma_busy, dma_spi_start;
    wire [7:0]  dma_spi_tx;
    wire        c_start = dma_busy ? dma_spi_start : cspi_start;     // the CPU side: its port or
    wire [7:0]  c_tx    = dma_busy ? dma_spi_tx    : cspi_tx;        // its DMA engine
    spi_master spi (.clk (clk), .rst_n (~rst), .clk_div (own_cpu ? cspi_div : spi_div),
                    .start (own_cpu ? c_start : spi_start), .tx (own_cpu ? c_tx : spi_tx),
                    .rx (spi_rx), .busy (spi_busy), .done (spi_done),
                    .sclk (sd_clk), .mosi (sd_mosi), .miso (sd_miso));
    assign sd_cs_n = ~(own_cpu ? cspi_cs : spi_cs);

    wire       eth_tx_req, eth_tx_valid, eth_tx_last, eth_tx_pop;
    wire [7:0] eth_tx_data;
`ifdef CPU_NEXT186
    localparam [7:0] DESIGN_ID = 8'd3;      // the SoC with Next186
`else
    localparam [7:0] DESIGN_ID = 8'd2;      // the SoC with MCL86
`endif
    bridge #(.AW(AW), .DESIGN_ID(DESIGN_ID), .DIV_BOOT(LINK_DIV)) br (
        .clk (clk), .rst (rst), .frame_ok (frame_ok), .frame_len (frame_len), .busy (busy),
        // (spi_done/spi_busy are shared; the bridge only drives SPI while the CPU is held)
        .buf_raddr (buf_raddr), .buf_rdata (buf_rdata),
        .tx_valid (tx_valid), .tx_data (tx_data), .tx_last (tx_last), .tx_ready (tx_ready),
        .tx_idle (tx_idle), .uart_busy (ut_busy), .div (div), .trial (trial),
        .mreq (b_mreq), .mwe (b_mwe), .mspace (b_mspace), .maddr (b_maddr), .mwdata (b_mwdata),
        .mbe (b_mbe), .mack (b_mack), .mrdata (mrdata), .mready (mready),
        .spi_div (spi_div), .spi_cs (spi_cs), .spi_start (spi_start), .spi_tx (spi_tx),
        .spi_rx (spi_rx), .spi_done (spi_done), .spi_busy (spi_busy),
        .com_tx_valid (ctx_n != 5'd0), .com_tx_data (ctxq[ctx_r]), .com_tx_n (ctx_n),
        .com_tx_pop (ctx_pop), .com_rx_valid (crx_valid), .com_rx_data (crx_data),
        .com_rx_ready (com_rx_ready),
        .eth_tx_req (eth_tx_req), .eth_tx_valid (eth_tx_valid), .eth_tx_data (eth_tx_data),
        .eth_tx_last (eth_tx_last), .eth_tx_pop (eth_tx_pop)
    );

    // ---------------------------------------------------------------- keyboard
    wire [7:0] kb_byte;
    wire       kb_valid;

    ps2_rx kbd (.clk (clk), .rst_n (~rst), .ps2_clk_raw (ps2_clk), .ps2_data_raw (ps2_data),
                .data (kb_byte), .data_valid (kb_valid));

    wire       x1_valid, x1_ready;
    wire [7:0] x1_data;
    kbd_xlat xl (.clk (clk), .rst (cpu_rst), .in_valid (kb_valid), .in_data (kb_byte),
                 .out_valid (x1_valid), .out_data (x1_data), .out_ready (x1_ready));

    // ---------------------------------------------------------------- the PC
    wire        c_mreq, c_mwe, c_mack, c_mburst;     // the CPU side of the arbiter (from the cache)
    wire [7:0]  c_mspace;
    wire [23:0] c_maddr;
    wire [15:0] c_mwdata;
    wire [1:0]  c_mbe;
    wire        x_mreq, x_mwe, x_mack;              // xt_core's memory port (into the cache)
    wire [7:0]  x_mspace;
    wire [23:0] x_maddr;
    wire [15:0] x_mwdata, x_mrdata;
    wire [1:0]  x_mbe;
    wire [13:0] crt_start, crt_cursor;
    wire        crt_wide;
    wire [5:0]  crt_cs;
    wire [3:0]  crt_ce;
    wire [1:0]  crt_ctl;
    wire        crt_gfx;
    wire [3:0]  crt_fg;
    wire        spk;
    wire [7:0]  xt_post;
    wire [15:0] cpu_cs, cpu_ip;
    wire        net_cs, net_we, net_wr, net_rd, net_wait, nic_irq;
    wire [4:0]  net_a;
    wire [7:0]  net_din, net_dout;
    wire        n_mreq, n_mwe, n_mack;
    wire [23:0] n_maddr;
    wire [15:0] n_mwdata;
    wire [1:0]  n_mbe;

    // NE2000-compatible network card at 300h, IRQ 3. Card memory: SDRAM 110000h (word 88000h).
    // Its frames are link channel 2, which the ESP routes (NAT) to the Wi-Fi network.
    ne2k #(.MEM_BASE(24'h088000)) nic (
        .clk (clk), .rst (rst), .soft_rst (cpu_rst),
        .io_cs (net_cs), .io_we (net_we), .io_a (net_a), .io_wr (net_wr), .io_rd (net_rd),
        .io_din (net_din), .io_dout (net_dout), .io_wait (net_wait), .irq (nic_irq),
        .m_req (n_mreq), .m_we (n_mwe), .m_addr (n_maddr), .m_wdata (n_mwdata), .m_be (n_mbe),
        .m_ack (n_mack), .m_rdata (mrdata),
        .rx_valid (dec_valid), .rx_first (dec_first), .rx_data (dec_data),
        .rx_end (fend), .rx_good (fend_good),
        .tx_req (eth_tx_req), .tx_valid (eth_tx_valid), .tx_data (eth_tx_data),
        .tx_last (eth_tx_last), .tx_pop (eth_tx_pop)
    );
    wire        dev_cs, dev_wr, dev_rd;
    wire [3:0]  dev_a;
    wire [7:0]  dev_din;
    reg  [7:0]  dev_dout;

    // onechip devices at 2C0h:
    //   2C0  SPI data: a write sends the byte (and receives one); a read returns the last byte.
    //        Both wait (the I/O cycle stalls) while a byte is still shifting.
    //   2C4  read: the last byte, and clock in the next one (sends FF): block reads are
    //        IN/STOSB/LOOP.  (Also waits.)
    //   2C1  read: bit 0 busy;  write: bit 0 = card select (1 = CS low)
    //   2C2  SPI clock divider (SCLK = 42.95 MHz / (2 x n)); 54 = 398 kHz, 2 = 10.7 MHz
    //   2C3  bit 0 boot ROM overlay (power-up 1; writing 0 hands FFC00-FFFFF back to SDRAM and
    //        write-protects C0000-FFFFF);  read: bit 0 overlay
    //   2C8-2CB  SD DMA (rtl/sd_dma.v): address, then 1 = card -> memory, 2 = memory -> card
    //   2C5  read: the DIP switches (bit 0 = SW1; ON = 1). SW1: turbo (planned); SW2: 128x48
    //        text at boot (fw/sdrom.asm); SW3 is the LCD scaler's scanline switch, not ours;
    //        SW4 (read by the display directly): 80x25 stretched to 960x750.
    reg [7:0] dip_s0, dip_s;
    always @(posedge clk) begin dip_s0 <= dip; dip_s <= dip_s0; end
    wire dev_data = (dev_a == 4'd0) || (dev_a == 4'd4);
    wire dev_wait = dev_cs && dev_data && (spi_busy || cspi_start);
    always @* begin
        case (dev_a)
            4'd0, 4'd4: dev_dout = spi_rx;
            4'd1: dev_dout = {7'd0, spi_busy | cspi_start};
            4'd2: dev_dout = cspi_div;
            4'd3: dev_dout = {7'd0, boot_overlay};
            4'd5: dev_dout = dip_s;
            4'd11: dev_dout = {7'd0, dma_busy};     // 2CBh: SD DMA busy
            default: dev_dout = 8'hFF;
        endcase
    end
    wire        ld_req;
    wire [7:0]  ld_cmd, ld_count;
    wire [31:0] ld_lba;
    wire [19:0] ld_addr;
    reg         ld_done, ld_err;
    reg  [1:0]  vbl_s, blk_s;
    wire        st_vblank, st_blank;
    always @(posedge clk) begin
        vbl_s <= {vbl_s[0], st_vblank};
        blk_s <= {blk_s[0], st_blank};
    end

    xt_core pc (
        .clk (clk), .rst (cpu_rst), .tick_pit (tick_pit), .turbo (cpu_turbo), .cc_div (cpu_ccdiv),
        .boot_overlay (boot_overlay),
        .m_req (x_mreq), .m_we (x_mwe), .m_space (x_mspace), .m_addr (x_maddr),
        .m_wdata (x_mwdata), .m_be (x_mbe), .m_ack (x_mack), .m_rdata (x_mrdata),
        .kb_valid (x1_valid), .kb_code (x1_data), .kb_ready (x1_ready), .spk (spk),
        .com_tx_valid (com_tx_valid), .com_tx_data (com_tx_data), .com_tx_ready (ctx_n != 5'd16),
        .com_rx_valid (u_take), .com_rx_data (cq_o), .com_rx_ready (u_rx_ready),
        .crt_start (crt_start), .crt_cursor (crt_cursor), .crt_wide (crt_wide), .crt_cur_start (crt_cs),
        .crt_cur_end (crt_ce), .crt_ctl (crt_ctl), .crt_gfx (crt_gfx), .crt_fg (crt_fg),
        .vid_vblank (vbl_s[1]), .vid_blank (blk_s[1]),
        .ld_req (ld_req), .ld_cmd (ld_cmd), .ld_lba (ld_lba), .ld_count (ld_count),
        .ld_addr (ld_addr), .ld_done (ld_done), .ld_err (ld_err),
        .dev_cs (dev_cs), .dev_a (dev_a), .dev_wr (dev_wr), .dev_rd (dev_rd), .dev_din (dev_din),
        .dev_dout (dev_dout), .dev_wait (dev_wait),
        .net_cs (net_cs), .net_we (net_we), .net_a (net_a), .net_wr (net_wr), .net_rd (net_rd),
        .net_din (net_din), .net_dout (net_dout), .net_wait (net_wait),
        .irq_ext ({4'd0, nic_irq, 1'b0}),          // NE2000 on IRQ 3
        .post (xt_post), .cpu_halted_dbg (), .dbg_cs (cpu_cs), .dbg_ip (cpu_ip)
    );

    assign dac_l = spk ? 6'h24 : 6'h1C;        // PC speaker (the laptop's knob sets the volume)
    assign dac_r = dac_l;

    // ---------------------------------------------------------------- memory arbiter
    // Three masters with the same hold-until-ack protocol: the CPU and the bridge (the one not
    // served last wins a tie), and the video row fetcher, which takes every other slot at most
    // when others are waiting (a row of 128 words then takes ~55 us of its 331 us).
    localparam G_NONE = 3'd0, G_CPU = 3'd1, G_BR = 3'd2, G_VID = 3'd3, G_NIC = 3'd4, G_DMA = 3'd5;
    reg  [2:0] grant;
    reg        last_cpu, last_vid, last_nic;
    wire       mack;
    wire       vf_req;
    wire        d_mreq, d_mwe, d_mack;
    wire [23:0] d_maddr;
    wire [15:0] d_mwdata;
    wire [1:0]  d_mbe;
    wire [13:0] vf_addr;
    always @(posedge clk) begin
        if (rst) begin
            grant <= G_NONE; last_cpu <= 1'b0; last_vid <= 1'b0; last_nic <= 1'b0;
        end else case (grant)
            G_NONE:
                if (vf_req && (!last_vid || !(c_mreq || b_mreq || n_mreq || d_mreq))) begin
                    grant <= G_VID; last_vid <= 1'b1;
                end else if (d_mreq) begin                  // SD DMA: one access per ~45 clocks
                    grant <= G_DMA; last_vid <= 1'b0;
                end else if (n_mreq && (!last_nic || !(c_mreq || b_mreq))) begin
                    grant <= G_NIC; last_nic <= 1'b1; last_vid <= 1'b0;
                end else if (c_mreq && (!b_mreq || !last_cpu)) begin
                    grant <= G_CPU; last_cpu <= 1'b1; last_vid <= 1'b0; last_nic <= 1'b0;
                end else if (b_mreq) begin
                    grant <= G_BR;  last_cpu <= 1'b0; last_vid <= 1'b0; last_nic <= 1'b0;
                end
            default:
                if (mack) grant <= G_NONE;
        endcase
    end
    wire        use_cpu = (grant == G_CPU);
    wire        use_vid = (grant == G_VID);
    wire        use_nic = (grant == G_NIC);
    wire        use_dma = (grant == G_DMA);
    wire        mreq    = use_cpu ? c_mreq : (grant == G_BR) ? b_mreq : use_vid ? vf_req :
                          use_nic ? n_mreq : use_dma ? d_mreq : 1'b0;
    wire        mwe     = use_cpu ? c_mwe    : use_vid ? 1'b0  : use_nic ? n_mwe : use_dma ? d_mwe : b_mwe;
    // the bridge's space 1 (video memory) is SDRAM at B8000: word 5C000h + offset
    wire [7:0]  mspace  = use_cpu ? c_mspace : use_vid ? 8'd1  : (use_nic || use_dma) ? 8'd0 : b_mspace;
    wire [23:0] maddr   = use_cpu ? c_maddr  : use_vid ? {10'd0, vf_addr} : use_nic ? n_maddr :
                          use_dma ? d_maddr : b_maddr;
    wire [15:0] mwdata  = use_cpu ? c_mwdata : use_nic ? n_mwdata : use_dma ? d_mwdata : b_mwdata;
    wire [1:0]  mbe     = use_cpu ? c_mbe    : use_vid ? 2'b11 : use_nic ? n_mbe : use_dma ? d_mbe : b_mbe;
    assign c_mack = mack && use_cpu;

    assign b_mack = mack && (grant == G_BR);
    wire   vf_ack = mack && use_vid;
    assign n_mack = mack && use_nic;

    // ---------------------------------------------------------------- SD DMA (2C8h-2CBh)
    sd_dma sddma (
        .clk (clk), .rst (cpu_rst),
        .wr (dev_wr && dev_a[3:2] == 2'b10), .a (dev_a[1:0]), .din (dev_din), .busy (dma_busy),
        .spi_start (dma_spi_start), .spi_tx (dma_spi_tx), .spi_done (spi_done), .spi_rx (spi_rx),
        .m_req (d_mreq), .m_we (d_mwe), .m_addr (d_maddr), .m_wdata (d_mwdata), .m_be (d_mbe),
        .m_ack (d_mack), .m_rdata (mrdata)
    );
    assign d_mack = mack && use_dma;

    // ---------------------------------------------------------------- SDRAM
    wire        sel_sd = (mspace == 8'd0) || (mspace == 8'd1);
    wire [23:0] sd_addr = (mspace == 8'd1) ? {5'd0, 5'b10111, maddr[13:0]} : maddr;
    wire        sd_ack;
    wire [15:0] sd_rdata;

    wire        sd_rvalid;
    wire [1:0]  sd_rword;
    sdram #(.INIT_CYCLES(SDRAM_INIT)) mem (
        .clk (clk), .rst (rst), .req (mreq && sel_sd), .we (mwe), .addr (sd_addr), .wdata (mwdata),
        .be (mbe), .burst (use_cpu && c_mburst), .ack (sd_ack), .rdata (sd_rdata),
        .rvalid (sd_rvalid), .rword (sd_rword), .ready (mready),
        .sdram_cke (sdram_cke), .sdram_cs_n (sdram_cs_n), .sdram_ras_n (sdram_ras_n),
        .sdram_cas_n (sdram_cas_n), .sdram_we_n (sdram_we_n), .sdram_ba (sdram_ba),
        .sdram_a (sdram_a), .sdram_dqm ({sdram_udqm, sdram_ldqm}), .sdram_dq (sdram_dq)
    );

    // ---------------------------------------------------------------- CPU cache
    // Next186 only: MCL86's microcode already takes 31 block RAMs (and MCL86 is microcode-bound,
    // so a cache gains it little); its build connects xt_core to the arbiter directly.
    // 8 KB between xt_core and the arbiter (rtl/cache.v). Line fills are SDRAM bursts; the
    // bridge's SDRAM writes (link disk, host loads) invalidate the lines they touch.
    wire [31:0] cache_hits, cache_misses;
`ifdef CPU_NEXT186
    cache cpu_cache (
        .clk (clk), .rst (cpu_rst),
        .c_req (x_mreq), .c_we (x_mwe), .c_space (x_mspace), .c_addr (x_maddr),
        .c_wdata (x_mwdata), .c_be (x_mbe), .c_ack (x_mack), .c_rdata (x_mrdata),
        .m_req (c_mreq), .m_we (c_mwe), .m_space (c_mspace), .m_addr (c_maddr),
        .m_wdata (c_mwdata), .m_be (c_mbe), .m_burst (c_mburst), .m_ack (c_mack),
        .m_rdata (mrdata), .m_rvalid (sd_rvalid && use_cpu), .m_rword (sd_rword),
        .snoop_we (mack && (grant == G_BR || grant == G_DMA) && mwe && sel_sd), .snoop_addr (sd_addr),
        .hits (cache_hits), .misses (cache_misses)
    );
`else
    assign c_mreq = x_mreq;   assign c_mwe = x_mwe;     assign c_mspace = x_mspace;
    assign c_maddr = x_maddr; assign c_mwdata = x_mwdata; assign c_mbe = x_mbe;
    assign c_mburst = 1'b0;   assign x_mack = c_mack;   assign x_mrdata = mrdata;
    assign cache_hits = 32'd0; assign cache_misses = 32'd0;
`endif

    // ---------------------------------------------------------------- boot ROM, video and board registers
    reg         l_busy, l_ack;
    reg  [15:0] l_rdata;
    wire        l_go = mreq && !sel_sd && !l_busy && !l_ack;

    // 1 KB boot ROM (space 4: CPU reads of FFC00-FFFFF while the overlay is on)
    reg [15:0] brom [0:511];
    reg [15:0] brom_q;
    initial $readmemh(`BOOTROM_HEX, brom);
    always @(posedge clk) brom_q <= brom[maddr[8:0]];


    // keyboard capture FIFO for the host (raw set 2), as in the probe
    (* ramstyle = "logic" *) reg [7:0] kb_mem [0:15];
    reg [3:0] kb_w, kb_r;
    reg [4:0] kb_n;
    reg [7:0] kb_drops;
    reg [8:0] kb_hold;
    wire      kb_pop = l_go && !mwe && mspace == 8'd3 && maddr[7] && mbe[0];

    reg [7:0]  post_host;
    reg        caps;                        // LED1 (see LEDs below)
    reg [19:0] hdd_hold;                    // LED2 while non-zero
    wire [7:0] post = cpu_run ? xt_post : post_host;

    // Board registers (space 3), word index maddr[7:0] (byte offset = 2 x word):
    //   0: LEDs (r): bit 0 Caps Lock, bit 1 disk activity   1: DIP (r), POST   2: kbd waiting, kbd dropped   3: COM1 RX free (r)
    //   4: CPU control (bit 0 run, bit 1 turbo, bit 2 boot ROM overlay), cc_div
    //   8: link disk: status (r: bit 0 request; w: bit 0 done, bit 1 error), command
    //   9-10: LBA   11: count   12-13: buffer address (20 bits)
    //   14: CPU CS   15: CPU IP (the prefetch pointer: a few bytes ahead), for debugging
    //   0x80+: keyboard pops
    reg [15:0] b_rd;
    always @* begin
        if (maddr[7])
            b_rd = {7'd0, kb_hold[8], kb_hold[7:0]};
        else case (maddr[3:0])
            4'd0:  b_rd = {14'd0, hdd_hold != 20'd0, caps};
            4'd1:  b_rd = {post, dip_s};
            4'd2:  b_rd = {kb_drops, 3'd0, kb_n};
            4'd3:  b_rd = {6'd0, com_free};            // COM1: bytes the host may send now
            4'd4:  b_rd = {cpu_ccdiv, 5'd0, boot_overlay, cpu_turbo, cpu_run};
            4'd8:  b_rd = {ld_cmd, 7'd0, ld_req};
            4'd9:  b_rd = ld_lba[15:0];
            4'd10: b_rd = ld_lba[31:16];
            4'd11: b_rd = {8'd0, ld_count};
            4'd12: b_rd = ld_addr[15:0];
            4'd13: b_rd = {12'd0, ld_addr[19:16]};
            4'd14: b_rd = cpu_cs;
            4'd15: b_rd = cpu_ip;
            default: b_rd = 16'h0000;
        endcase
    end

    always @(posedge clk) begin
        ld_done <= 1'b0;
        if (rst) begin
            kb_w <= 4'd0; kb_r <= 4'd0; kb_n <= 5'd0; kb_drops <= 8'd0; kb_hold <= 9'd0;
            post_host <= 8'd0;
            cpu_run <= 1'b1; cpu_turbo <= 1'b1; cpu_ccdiv <= 8'd6; ld_err <= 1'b0;
            boot_overlay <= 1'b1;               // standalone: start in the SD boot ROM
            cspi_div <= 8'd54; cspi_tx <= 8'hFF; cspi_cs <= 1'b0; cspi_start <= 1'b0;
        end else begin
            // CPU side of the SPI port and the overlay switch
            cspi_start <= 1'b0;
            if (dev_rd && dev_a == 4'd4) begin cspi_tx <= 8'hFF; cspi_start <= 1'b1; end
            if (dev_wr) case (dev_a)
                4'd0: begin cspi_tx <= dev_din; cspi_start <= 1'b1; end   // (dev_wait held it until idle)
                4'd1: cspi_cs  <= dev_din[0];
                4'd2: cspi_div <= (dev_din == 8'd0) ? 8'd1 : dev_din;
                4'd3: boot_overlay <= dev_din[0];
                default: ;
            endcase
            if (!cpu_run) cspi_cs <= 1'b0;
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
            if (l_go && mwe && mspace == 8'd3 && !maddr[7]) case (maddr[3:0])
                4'd1: if (mbe[1]) post_host <= mwdata[15:8];
                4'd2: if (mbe[1]) kb_drops <= 8'd0;
                4'd4: begin
                    if (mbe[0]) begin
                        cpu_run <= mwdata[0]; cpu_turbo <= mwdata[1]; boot_overlay <= mwdata[2];
                    end
                    if (mbe[1]) cpu_ccdiv <= (mwdata[15:8] == 8'd0) ? 8'd1 : mwdata[15:8];
                end
                4'd8: if (mbe[0] && mwdata[0]) begin ld_done <= 1'b1; ld_err <= mwdata[1]; end
                default: ;
            endcase
        end
    end

    // video registers (space 2), used while the CPU is held
    reg [13:0] v_start, v_cursor;
    reg [5:0]  v_cs;
    reg [3:0]  v_ce;
    reg [2:0]  v_ctl;                       // {wide, video on, blink}
    reg [15:0] v_rd;
    wire        vid_wide  = cpu_run ? crt_wide  : v_ctl[2];
    wire [13:0] vid_start = cpu_run ? crt_start : v_start;
    always @* begin
        case (maddr[1:0])
            2'd0: v_rd = {2'd0, vid_start};               // the start on screen now
            2'd1: v_rd = {2'd0, v_cursor};
            2'd2: v_rd = {4'd0, v_ce, 2'b00, v_cs};
            default: v_rd = {vid_wide, 12'd0, v_ctl};     // bit 15: the layout on screen now
        endcase
    end

    always @(posedge clk) begin
        l_ack <= 1'b0;
        if (rst) begin
            l_busy <= 1'b0; v_start <= 14'd0; v_cursor <= 14'h3FFF; v_cs <= 6'd14; v_ce <= 4'd15;
            v_ctl <= 3'b011; l_rdata <= 16'h0000;
        end else if (l_go) begin
            l_busy <= 1'b1;
            if (mwe && mspace == 8'd2) case (maddr[1:0])
                2'd0: begin
                    if (mbe[0]) v_start[7:0]  <= mwdata[7:0];
                    if (mbe[1]) v_start[13:8] <= mwdata[13:8];
                end
                2'd1: begin
                    if (mbe[0]) v_cursor[7:0]  <= mwdata[7:0];
                    if (mbe[1]) v_cursor[13:8] <= mwdata[13:8];
                end
                2'd2: begin
                    if (mbe[0]) v_cs <= mwdata[5:0];
                    if (mbe[1]) v_ce <= mwdata[11:8];
                end
                default: if (mbe[0]) v_ctl <= mwdata[2:0];
            endcase
        end else if (l_busy) begin
            l_busy  <= 1'b0;
            l_ack   <= 1'b1;
            l_rdata <= (mspace == 8'd2) ? v_rd :
                       (mspace == 8'd3) ? b_rd :
                       (mspace == 8'd4) ? brom_q : 16'hFFFF;
        end
    end

    assign mack   = sd_ack | l_ack;
    assign mrdata = l_ack ? l_rdata : sd_rdata;

    // ---------------------------------------------------------------- video row fetcher
    // On each request from the renderer (a toggle from the pixel clock), copy into the line
    // buffer half for the request's parity:
    //   text: one row of 80 or 128 cells from B8000 + start + row * columns (wrapping in 32 KB)
    //   graphics: a pair of lines p, 40 words each from the even and odd banks: words
    //     bank * 1000h + ((start + p * 40) mod 1000h), to half offsets 0 and 64
    wire        vid_gfx = cpu_run && crt_gfx;
    wire        fr_tgl;
    wire [6:0]  fr_row;
    reg  [2:0]  fr_s;
    reg         vf_act, vf_half, vf_gfx, vf_bank, lb_we;
    reg  [6:0]  vf_col, vf_last;
    reg  [13:0] vf_a;
    reg  [11:0] vf_base;
    reg  [7:0]  lb_waddr;
    reg  [15:0] lb_wdata;
    wire [11:0] vf_gbase = vid_start[11:0] + {fr_row, 5'b0} + {2'b0, fr_row, 3'b0};   // + p * 40
    assign vf_req  = vf_act;
    assign vf_addr = vf_a;
    always @(posedge clk) begin
        fr_s  <= {fr_s[1:0], fr_tgl};
        lb_we <= 1'b0;
        if (rst) begin
            vf_act <= 1'b0; vf_col <= 7'd0; vf_last <= 7'd79; vf_half <= 1'b0; vf_a <= 14'd0;
            vf_gfx <= 1'b0; vf_bank <= 1'b0; vf_base <= 12'd0;
        end else if (!vf_act) begin
            if (fr_s[2] ^ fr_s[1]) begin            // fr_row has been stable for >= 2 clocks
                vf_act  <= 1'b1;
                vf_col  <= 7'd0;
                vf_half <= fr_row[0];
                vf_gfx  <= vid_gfx;
                vf_bank <= 1'b0;
                vf_base <= vf_gbase;
                vf_last <= vid_gfx ? 7'd39 : vid_wide ? 7'd127 : 7'd79;
                vf_a    <= vid_gfx  ? {2'b00, vf_gbase} :
                           vid_start + (vid_wide ? {fr_row, 7'b0}
                                                 : {1'b0, fr_row, 6'b0} + {3'b0, fr_row, 4'b0});
            end
        end else if (vf_ack) begin
            lb_we    <= 1'b1;
            lb_waddr <= vf_gfx ? {vf_half, vf_bank, vf_col[5:0]} : {vf_half, vf_col};
            lb_wdata <= mrdata;
            vf_col   <= vf_col + 7'd1;
            vf_a     <= vf_gfx ? {1'b0, vf_bank, vf_a[11:0] + 12'd1} : vf_a + 14'd1;
            if (vf_col == vf_last) begin
                if (vf_gfx && !vf_bank) begin       // even line done: the odd one, same offset
                    vf_bank <= 1'b1;
                    vf_col  <= 7'd0;
                    vf_a    <= {2'b01, vf_base};
                end else
                    vf_act <= 1'b0;
            end
        end
    end

    cga_text vid (
        .pclk          (pclk),
        .prst          (prst),
        .reg_start     (vid_start),
        .reg_wide      (vid_wide),
        .reg_stretch   (dip_s[3]),              // DIP SW4: 80x25 stretched to 960x750
        .reg_cursor    (cpu_run ? crt_cursor : v_cursor),
        .reg_cur_start (cpu_run ? {crt_cs[5], crt_cs[3:0]} : {v_cs[5], v_cs[3:0]}),
        .reg_cur_end   (cpu_run ? crt_ce : v_ce),
        .reg_blink     (cpu_run ? crt_ctl[0] : v_ctl[0]),
        .reg_enable    (cpu_run ? crt_ctl[1] : v_ctl[1]),
        .reg_gfx       (vid_gfx),
        .reg_fg        (crt_fg),
        .lb_wclk (clk), .lb_we (lb_we), .lb_waddr (lb_waddr), .lb_wdata (lb_wdata),
        .fr_tgl (fr_tgl), .fr_row (fr_row),
        .r (vga_r), .g (vga_g), .b (vga_b), .hsync (vga_hs), .vsync (vga_vs),
        .st_vblank     (st_vblank),
        .st_blank      (st_blank)
    );

    // ---------------------------------------------------------------- LEDs
    // LED1 = Caps Lock, tracked from the set-1 bytes the PC takes: it toggles on each Caps Lock
    // release (3Ah + 80h, not after E0), as ELKS's kbd-scancode driver does, so held-key
    // repeats don't flip it. Off at reset, like ELKS's own state. (A keyboard in raw mode, or a
    // byte the translator drops, can leave the LED out of step until the next press.)
    reg x1_e0;
    always @(posedge clk) begin
        if (cpu_rst) begin
            caps <= 1'b0; x1_e0 <= 1'b0;
        end else if (x1_valid && x1_ready) begin
            x1_e0 <= (x1_data == 8'hE0);
            if (x1_data == 8'hBA && !x1_e0) caps <= ~caps;
        end
    end

    // LED2 = disk activity: SPI traffic with the SD card selected (the CPU's disk ROM, its DMA,
    // or the host), or a link-disk request waiting; held on for >= 24 ms so one sector shows.
    always @(posedge clk) begin
        if (rst)
            hdd_hold <= 20'd0;
        else if ((spi_busy && !sd_cs_n) || ld_req)
            hdd_hold <= 20'hFFFFF;
        else if (hdd_hold != 20'd0)
            hdd_hold <= hdd_hold - 20'd1;
    end
    assign led  = {6'd0, hdd_hold != 20'd0, caps};
    assign led9 = 1'b0;
endmodule
