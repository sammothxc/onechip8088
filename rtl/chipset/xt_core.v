// The PC/XT around the CPU: cpu86 plus address decode, the PIC, PIT, PPI, COM1, the POST port
// and the CGA registers. Memory goes out on a request/ack port (the same protocol as the
// bridge's), so the top level can arbitrate it with the debug bridge.
//
// Memory map (CPU physical addresses):
//   B8000-BFFFF  text video memory: ordinary SDRAM (the display fetches rows from it)
//   everything else  SDRAM (space 0) at the same address. The disk ROM (C8000-C87FF) and the
//                    BIOS (FC000-FFFFF) are write-protected so they behave as ROM; the rest of
//                    C0000-FBFFF is RAM (upper memory blocks)
//   with boot_overlay set: reads of FFC00-FFFFF come from the 1 KB boot ROM (space 4), and
//                    C0000-FFFFF is writable, so the SD loader can put the BIOS in place
// I/O map:
//   20-21 PIC   40-43 PIT   60-63 PPI (keyboard, speaker, switches)   80 POST code
//   A0 NMI mask (stored only)   3D0-3D7 CRTC index/data (even/odd)   3D8 mode   3D9 colour
//   3DA status   3F8-3FF COM1   2B0-2BF link-disk mailbox (linkdisk.v; served through ld_*)
//   2C0-2CF onechip devices (dev_* port)   300-31F network card (net_* port)   anything else reads FF
// (Not 300h: ELKS probes an NE2000 there, and its probe writes would fire mailbox commands.)
//
// IRQs: 0 PIT counter 0, 1 keyboard, 4 COM1, others from irq_ext.
module xt_core (
    input  wire        clk,
    input  wire        rst,             // CPU and chipset reset
    input  wire        tick_pit,        // 1.193182 MHz enable
    input  wire        turbo,
    input  wire [7:0]  cc_div,
    input  wire        boot_overlay,

    // memory port (space: 0 SDRAM, 4 boot ROM; addr in 16-bit words; one byte lane per access)
    output reg         m_req,
    output reg         m_we,
    output reg  [7:0]  m_space,
    output reg  [23:0] m_addr,
    output reg  [15:0] m_wdata,
    output reg  [1:0]  m_be,
    input  wire        m_ack,
    input  wire [15:0] m_rdata,

    // keyboard (set-1 bytes) and speaker
    input  wire        kb_valid,
    input  wire [7:0]  kb_code,
    output wire        kb_ready,
    output wire        spk,

    // COM1
    output wire        com_tx_valid,
    output wire [7:0]  com_tx_data,
    input  wire        com_tx_ready,
    input  wire        com_rx_valid,
    input  wire [7:0]  com_rx_data,
    output wire        com_rx_ready,

    // CGA register state for the renderer
    output reg  [13:0] crt_start,       // cells (word offsets from B8000)
    output reg  [13:0] crt_cursor,
    output wire        crt_wide,        // R1 (characters per row) > 80: the 128x48 full-panel layout
    output wire [5:0]  crt_cur_start,   // 16-line units; bit 5 = off
    output wire [3:0]  crt_cur_end,
    output wire [1:0]  crt_ctl,         // {video on, blink}
    output wire        crt_gfx,         // mode register bit 1: graphics (shown as 640x200, 1 bpp)
    output wire [3:0]  crt_fg,          // colour register 3D9h bits 3:0: the graphics foreground
    input  wire        vid_vblank,      // synchronized to clk
    input  wire        vid_blank,       // horizontal or vertical blank

    // link-disk mailbox server side (see linkdisk.v)
    output wire        ld_req,
    output wire [7:0]  ld_cmd,
    output wire [31:0] ld_lba,
    output wire [7:0]  ld_count,
    output wire [19:0] ld_addr,
    input  wire        ld_done,
    input  wire        ld_err,

    // onechip devices at 2C0h-2CFh
    output wire        dev_cs,
    output wire [3:0]  dev_a,
    output wire        dev_wr,
    output wire        dev_rd,
    output wire [7:0]  dev_din,
    input  wire [7:0]  dev_dout,
    input  wire        dev_wait,        // hold the current dev_* I/O cycle (no ack, no strobes)

    // network card window, 300h-31Fh (NE2000)
    output wire        net_cs,          // an I/O cycle there is pending
    output wire        net_we,
    output wire [4:0]  net_a,
    output wire        net_wr,
    output wire        net_rd,
    output wire [7:0]  net_din,
    input  wire [7:0]  net_dout,
    input  wire        net_wait,

    input  wire [7:2]  irq_ext,         // IRQ2,3,5,6,7 (bit 4 unused: COM1 is internal)
    output reg  [7:0]  post,
    output wire        cpu_halted_dbg,
    output wire [15:0] dbg_cs,
    output wire [15:0] dbg_ip
);
    // ---------------------------------------------------------------- CPU
    wire        bus_req, bus_we, bus_io, bus_inta, bus_second, bus_ack;
    wire [19:0] bus_addr;
    wire [7:0]  bus_wdata;
    reg  [7:0]  bus_rdata;
    // 16-bit transfers (Next186 only): bus_wide with an even address moves a whole word in one
    // memory cycle, the high byte on bus_wdata_hi / bus_rdata_hi. I/O and INTA stay byte-wide.
    wire        bus_wide;
    wire [7:0]  bus_wdata_hi;
    reg  [7:0]  bus_rdata_hi;
    reg         ack_r;
    wire        intr;
    assign bus_ack = ack_r;
    assign cpu_halted_dbg = 1'b0;

    // The CPU: MCL86 (8088) or, built with CPU_NEXT186, Next186 (80186). Same bus either way.
`ifdef CPU_NEXT186
    next186_cpu cpu (
`else
    cpu86 cpu (
`endif
        .clk        (clk),
        .rst        (rst),
        .turbo      (turbo),
        .cc_div     (cc_div),
        .nmi        (1'b0),
        .intr       (intr),
        .bus_req    (bus_req),
        .bus_addr   (bus_addr),
        .bus_we     (bus_we),
        .bus_io     (bus_io),
        .bus_inta   (bus_inta),
        .bus_second (bus_second),
        .bus_wdata  (bus_wdata),
        .bus_ack    (bus_ack),
        .bus_rdata  (bus_rdata),
`ifdef CPU_NEXT186
        .bus_wide     (bus_wide),
        .bus_wdata_hi (bus_wdata_hi),
        .bus_rdata_hi (bus_rdata_hi),
`endif
        .dbg_cs     (dbg_cs),
        .dbg_ip     (dbg_ip)
    );

`ifndef CPU_NEXT186
    assign bus_wide     = 1'b0;                 // MCL86: one byte per cycle, as an 8088
    assign bus_wdata_hi = 8'h00;
`endif

    // ---------------------------------------------------------------- I/O decode
    wire [15:0] ioa = bus_addr[15:0];
    wire sel_pic  = (ioa[15:1] == 15'h0010);
    wire sel_pit  = (ioa[15:2] == 14'h0010);
    wire sel_ppi  = (ioa[15:2] == 14'h0018);
    wire sel_post = (ioa == 16'h0080);
    wire sel_nmi  = (ioa == 16'h00A0);
    wire sel_crtc = (ioa[15:3] == 13'h007A);           // 3D0-3D7
    wire sel_mode = (ioa == 16'h03D8);
    wire sel_colr = (ioa == 16'h03D9);
    wire sel_stat = (ioa == 16'h03DA);
    wire sel_com  = (ioa[15:3] == 13'h007F);           // 3F8-3FF
    wire sel_ld   = (ioa[15:4] == 12'h02B);
    wire sel_dev  = (ioa[15:4] == 12'h02C);
    wire sel_net  = (ioa[15:5] == 11'h018);           // 300-31F

    localparam X_IDLE = 2'd0, X_IO = 2'd1, X_MEM = 2'd2;
    reg  [1:0] xs;
    wire stall = bus_io && ((sel_dev && dev_wait) || (sel_net && net_wait));
    wire go    = bus_req && !ack_r && xs == X_IDLE && !stall;
    wire io_wr = go && bus_io && bus_we;
    wire io_rd = go && bus_io && !bus_we;

    // ---------------------------------------------------------------- devices
    wire [7:0] pic_dout, pit_dout, ppi_dout, com_dout, pic_vec;
    wire [2:0] pit_out;
    wire       pit2_gate, spk_data, irq1, com_irq;

    pic8259 pic (
        .clk (clk), .rst (rst), .cs (sel_pic), .a0 (ioa[0]), .wr (io_wr), .rd (io_rd),
        .din (bus_wdata), .dout (pic_dout),
        .inta_first (go && bus_inta && !bus_second), .inta_second (go && bus_inta && bus_second),
        .vector (pic_vec),
        .ir ({irq_ext[7:5], com_irq, irq_ext[3:2], irq1, pit_out[0]}), .intr (intr)
    );

    pit8253 pit (
        .clk (clk), .rst (rst), .tick (tick_pit), .cs (sel_pit), .a (ioa[1:0]), .wr (io_wr),
        .rd (io_rd), .din (bus_wdata), .dout (pit_dout), .gate ({pit2_gate, 2'b11}),
        .out (pit_out)
    );

    ppi_xt ppi (
        .clk (clk), .rst (rst), .cs (sel_ppi), .a (ioa[1:0]), .wr (io_wr), .din (bus_wdata),
        .dout (ppi_dout), .kb_valid (kb_valid), .kb_code (kb_code), .kb_ready (kb_ready),
        .irq1 (irq1), .pit2_out (pit_out[2]), .pit2_gate (pit2_gate), .spk_data (spk_data)
    );
    assign spk = pit_out[2] & spk_data;

    uart8250 com1 (
        .clk (clk), .rst (rst), .cs (sel_com), .a (ioa[2:0]), .wr (io_wr), .rd (io_rd),
        .din (bus_wdata), .dout (com_dout),
        .tx_valid (com_tx_valid), .tx_data (com_tx_data), .tx_ready (com_tx_ready),
        .rx_valid (com_rx_valid), .rx_data (com_rx_data), .rx_ready (com_rx_ready),
        .irq (com_irq)
    );

    wire [7:0] ld_dout;
    linkdisk ld (
        .clk (clk), .rst (rst), .cs (sel_ld), .a (ioa[3:0]), .wr (io_wr), .din (bus_wdata),
        .dout (ld_dout), .req (ld_req), .cmd (ld_cmd), .lba (ld_lba), .count (ld_count),
        .addr (ld_addr), .done (ld_done), .err (ld_err)
    );

    assign dev_cs  = sel_dev && bus_io;
    assign dev_a   = ioa[3:0];
    assign dev_wr  = io_wr && sel_dev;
    assign dev_rd  = io_rd && sel_dev;
    assign dev_din = bus_wdata;
    assign net_cs  = sel_net && bus_io && bus_req;
    assign net_we  = bus_we;
    assign net_a   = ioa[4:0];
    assign net_wr  = io_wr && sel_net;
    assign net_rd  = io_rd && sel_net;
    assign net_din = bus_wdata;

    // ---- CGA: 6845 subset (R1 and R6: R1 > 80 selects the 128x48 layout; R10-R15) plus mode,
    // colour and status. Graphics (mode bit 1) is always shown as 640x200 mono (BIOS mode 6):
    // foreground = colour register bits 3:0, background black. Modes 4/5 (320x200, 2 bpp) aren't
    // decoded; they show as mono pixel pairs.
    reg [7:0] r1, r6;                   // horizontal and vertical displayed
    assign crt_wide = (r1 > 8'd80);
    reg [4:0] crtc_idx;
    reg [6:0] r10;                      // cursor start (bits 6:5: 01/11 = no cursor)
    reg [4:0] r11;                      // cursor end
    reg [7:0] mode_reg, colr_reg, nmi_mask;
    // CGA cursor lines count 0-7 within an 8-line cell; our cells are 16 lines.
    assign crt_cur_start = {r10[5], 1'b0, r10[2:0], 1'b0};
    assign crt_cur_end   = {r11[2:0], 1'b1};
    assign crt_ctl       = {mode_reg[3], mode_reg[5]};
    assign crt_gfx       = mode_reg[1];
    assign crt_fg        = colr_reg[3:0];
    wire [7:0] crtc_q = (crtc_idx == 5'd10) ? {1'b0, r10} :
                        (crtc_idx == 5'd11) ? {3'b0, r11} :
                        (crtc_idx == 5'd1)  ? r1 :
                        (crtc_idx == 5'd6)  ? r6 :
                        (crtc_idx == 5'd12) ? {2'b0, crt_start[13:8]} :
                        (crtc_idx == 5'd13) ? crt_start[7:0] :
                        (crtc_idx == 5'd14) ? {2'b0, crt_cursor[13:8]} :
                        (crtc_idx == 5'd15) ? crt_cursor[7:0] : 8'h00;

    always @(posedge clk) begin
        if (rst) begin
            crtc_idx <= 5'd0; r10 <= 7'h06; r11 <= 5'h07;
            crt_start <= 14'd0; crt_cursor <= 14'd0; r1 <= 8'd80; r6 <= 8'd25;
            mode_reg <= 8'h29; colr_reg <= 8'h00; nmi_mask <= 8'h00; post <= 8'h00;
        end else if (io_wr) begin
            if (sel_crtc && !ioa[0]) crtc_idx <= bus_wdata[4:0];
            if (sel_crtc && ioa[0]) case (crtc_idx)
                5'd10: r10 <= bus_wdata[6:0];
                5'd11: r11 <= bus_wdata[4:0];
                5'd1:  r1 <= bus_wdata;
                5'd6:  r6 <= bus_wdata;
                5'd12: crt_start[13:8]  <= bus_wdata[5:0];
                5'd13: crt_start[7:0]   <= bus_wdata;
                5'd14: crt_cursor[13:8] <= bus_wdata[5:0];
                5'd15: crt_cursor[7:0]  <= bus_wdata;
                default: ;
            endcase
            if (sel_mode) mode_reg <= bus_wdata;
            if (sel_colr) colr_reg <= bus_wdata;
            if (sel_nmi)  nmi_mask <= bus_wdata;
            if (sel_post) post     <= bus_wdata;
        end
    end

    wire [7:0] io_q = sel_pic  ? pic_dout :
                      sel_pit  ? pit_dout :
                      sel_ppi  ? ppi_dout :
                      sel_post ? post :
                      (sel_crtc && ioa[0]) ? crtc_q :
                      sel_stat ? {4'hF, vid_vblank, 2'b00, vid_blank} :
                      sel_com  ? com_dout :
                      sel_ld   ? ld_dout :
                      sel_dev  ? dev_dout :
                      sel_net  ? net_dout : 8'hFF;

    // ---------------------------------------------------------------- bus cycle sequencing
    // ROM: the SD/link disk ROM (C8000-C87FF) and the BIOS (FC000-FFFFF). The rest of C0000-FBFFF
    // is ordinary RAM: upper memory blocks for ELKS (umb=).
    wire       is_rom  = (bus_addr[19:11] == 9'h190) ||             // C8000-C87FF
                         (bus_addr[19:14] == 6'h3F);                // FC000-FFFFF
    wire       is_boot = boot_overlay && (bus_addr[19:10] == 10'h3FF);   // FFC00-FFFFF

    always @(posedge clk) begin
        ack_r <= 1'b0;
        if (rst) begin
            xs <= X_IDLE; m_req <= 1'b0; m_we <= 1'b0; m_space <= 8'd0; m_addr <= 24'd0;
            m_wdata <= 16'd0; m_be <= 2'b01; bus_rdata <= 8'hFF;
        end else case (xs)
            X_IDLE:
                if (go) begin
                    if (bus_inta) begin
                        bus_rdata <= pic_vec;                       // valid on the second INTA
                        ack_r     <= 1'b1;
                    end else if (bus_io) begin
                        bus_rdata <= io_q;
                        ack_r     <= 1'b1;
                    end else if (bus_we && is_rom && !boot_overlay) begin
                        ack_r     <= 1'b1;                          // ROM: write ignored
                    end else begin
                        m_req   <= 1'b1;
                        m_we    <= bus_we;
                        m_space <= (is_boot && !bus_we) ? 8'd4 : 8'd0;
                        m_addr  <= (is_boot && !bus_we) ? {15'd0, bus_addr[9:1]} :
                                   {5'd0, bus_addr[19:1]};
                        m_wdata <= (bus_wide && !bus_addr[0]) ? {bus_wdata_hi, bus_wdata}
                                                              : {bus_wdata, bus_wdata};
                        m_be    <= (bus_wide && !bus_addr[0]) ? 2'b11 :
                                   bus_addr[0] ? 2'b10 : 2'b01;
                        xs      <= X_MEM;
                    end
                end
            X_MEM:
                if (m_ack) begin
                    m_req     <= 1'b0;
                    bus_rdata    <= (m_be == 2'b10) ? m_rdata[15:8] : m_rdata[7:0];
                    bus_rdata_hi <= m_rdata[15:8];
                    ack_r     <= 1'b1;
                    xs        <= X_IDLE;
                end
            default: xs <= X_IDLE;
        endcase
    end
endmodule
