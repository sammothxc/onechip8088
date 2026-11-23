// NE2000-compatible network card (DP8390 subset) for onechip8088, modelled on what QEMU's ne2000.c
// does, since that is what ELKS's ne2k driver is most tested against.
//
// ISA side: 32 I/O ports (300h-31Fh). 00-0F DP8390 registers (pages 0/1/2 by CR.PS), 10-1E the
// remote-DMA data port (any of them: the 8088 splits the driver's word I/O into byte cycles at
// 310h and 311h, and each byte cycle just moves one byte), 1F reset. IRQ = ISR & IMR.
//
// Card memory: 64 KB in SDRAM (byte address MEM_BASE + card address), through a memory port with
// the SoC's hold-until-ack protocol. Card addresses 0000-001F read the station address PROM
// (the MAC doubled, then 57h 57h: QEMU's layout, which ELKS takes for a 16-bit NE2000).
//
// Remote DMA: reads are prefetched one byte ahead, writes are posted; a data port access that
// would have to wait for SDRAM holds the I/O cycle (io_wait). Like QEMU, the address wraps from
// PSTOP to PSTART, and RDC sets when the count reaches zero.
//
// Network side (link channel 2):
//   receive is cut-through: rx_* is the link's decoded byte stream. A frame whose first byte is 2
//   is written into the receive ring as it arrives, from CURR + 4. At its end, if the CRC was good
//   and the address matches (ours, or broadcast with RCR.AB, or anything with RCR.PRO), the
//   4-byte header goes in and CURR advances (frames shorter than 60 bytes count as 60); otherwise
//   nothing is committed. A frame that might not fit (QEMU's rule: less than 1518 bytes free) is
//   dropped and counted in CNTR2 (missed).
//   transmit: CR.TXP (with the card started and not in loopback) streams TBCR bytes from TPSR on
//   tx_*: tx_req while a frame is waiting, tx_valid/tx_data/tx_last per byte, tx_pop takes one.
//   When the last byte is taken: TSR = 01h, ISR.PTX, CR.TXP clears. Once the bridge has taken a
//   frame's first byte it waits for the rest, so a reset or a new transmit mid-frame ends that
//   frame with one more byte, marked last (the ESP drops the truncated frame).
module ne2k #(
    parameter [23:0] MEM_BASE = 24'h088000,     // SDRAM word address of card address 0000
    parameter [47:0] MAC      = 48'h020C8800000F
) (
    input  wire        clk,
    input  wire        rst,                 // system reset
    input  wire        soft_rst,            // the PC's reset (RESET DRV): the card resets, but a
                                            // frame the bridge has started is still finished

    // ISA I/O (from xt_core: strobes for one cycle when the cycle completes)
    input  wire        io_cs,               // an I/O cycle at 300h-31Fh is pending
    input  wire        io_we,               // its direction
    input  wire [4:0]  io_a,
    input  wire        io_wr,
    input  wire        io_rd,
    input  wire [7:0]  io_din,
    output reg  [7:0]  io_dout,
    output wire        io_wait,
    output wire        irq,

    // card memory in SDRAM
    output reg         m_req,
    output reg         m_we,
    output reg  [23:0] m_addr,
    output reg  [15:0] m_wdata,
    output reg  [1:0]  m_be,
    input  wire        m_ack,
    input  wire [15:0] m_rdata,

    // link channel 2 in: the decoded byte stream of every link frame
    input  wire        rx_valid,
    input  wire        rx_first,            // the first byte of a frame (its channel)
    input  wire [7:0]  rx_data,
    input  wire        rx_end,              // the frame ended ...
    input  wire        rx_good,             // ... with a good CRC

    // link channel 2 out
    output wire        tx_req,
    output wire        tx_valid,
    output wire [7:0]  tx_data,
    output wire        tx_last,
    input  wire        tx_pop
);
    // ------------------------------------------------------------------ registers
    reg  [7:0]  cr, pstart, pstop, bnry, tpsr, isr, rcr, tcr, dcr, imr, curr, tsr, rsr, cntr2;
    reg  [15:0] tbcr, rsar, rbcr;
    reg  [47:0] par;
    reg  [63:0] mar;

    wire        started = cr[1] && !cr[0];
    wire [1:0]  ps      = cr[7:6];
    wire        dport   = (io_a[4] && io_a != 5'h1F);
    wire        rport   = (io_a == 5'h1F);
    assign irq = |(isr[6:0] & imr[6:0]);

    function [7:0] prom;                    // station address PROM, as card memory 0000-001F
        input [4:0] a;
        input [47:0] mac;
        case (a[4:1])
            4'd0: prom = mac[47:40];
            4'd1: prom = mac[39:32];
            4'd2: prom = mac[31:24];
            4'd3: prom = mac[23:16];
            4'd4: prom = mac[15:8];
            4'd5: prom = mac[7:0];
            4'd7: prom = 8'h57;
            default: prom = 8'h00;
        endcase
    endfunction

    // next card address after a, with the ring wrap at PSTOP (QEMU does this for remote DMA too)
    function [15:0] adv;
        input [15:0] a;
        input [7:0]  start, stop;
        adv = (a + 16'd1 == {stop, 8'h00}) ? {start, 8'h00} : a + 16'd1;
    endfunction

    // ------------------------------------------------------------------ memory port users
    // remote DMA read prefetch / posted write
    reg         pre_valid, pre_want;        // pre_data holds card memory at rsar
    reg  [7:0]  pre_data;
    reg         wpend;                      // a data port write waiting for SDRAM
    reg  [15:0] w_addr;
    reg  [7:0]  w_data;
    // receive
    reg         rx_on, rx_commit;
    reg  [15:0] rx_addr;                    // where the next byte goes
    reg  [10:0] rx_cnt;                     // bytes after the channel byte (data + 2 CRC)
    reg  [7:0]  rx_page;                    // CURR when the frame started
    reg  [47:0] rx_dst;
    reg         rx_phy;                     // multicast/broadcast destination (header status 21h)
    reg  [7:0]  rq_d [0:3];                 // a small queue of bytes for SDRAM
    reg  [15:0] rq_a [0:3];
    reg  [1:0]  rq_w, rq_r;
    reg  [2:0]  rq_n;
    reg  [1:0]  hdr_i;                      // header byte being written at commit
    reg  [7:0]  rx_next;
    reg  [15:0] rx_total;
    // transmit
    reg         tx_on;
    reg  [15:0] tx_addr, tx_left, tx_fetched, tx_total;
    reg  [7:0]  tf_d [0:7];                 // fetched bytes for the bridge
    reg  [2:0]  tf_w, tf_r;
    reg  [3:0]  tf_n;
    reg         tx_gen, m_gen;              // a transmit fetch from before a flush is dropped
    reg         tx_flush;                   // (blocking temporary in the main block)

    reg         tx_mid, tx_abort;           // the bridge is inside a frame / end it now
    assign tx_req   = tx_on && (tf_n != 4'd0) && !tx_abort;
    assign tx_valid = (tf_n != 4'd0) || tx_abort;
    assign tx_data  = tx_abort ? 8'h00 : tf_d[tf_r];
    assign tx_last  = tx_abort || ((tf_n != 4'd0) && (tx_left == 16'd1));

    // (only the system reset clears this: the bridge must never be left inside a frame)
    always @(posedge clk) begin
        if (rst) begin
            tx_mid <= 1'b0; tx_abort <= 1'b0;
        end else begin
            if (tx_pop && tx_valid) begin
                tx_mid <= !tx_last;
                if (tx_abort) tx_abort <= 1'b0;
            end
            if ((soft_rst || tx_flush) && tx_mid && !(tx_pop && tx_valid && tx_last))
                tx_abort <= 1'b1;
        end
    end

    // QEMU's "buffer full" test: less than one maximum frame (1514 + 4) free in the ring
    wire [15:0] ring_bytes = {pstop - pstart, 8'h00};
    wire [15:0] free_bytes = (curr < bnry) ? {bnry - curr, 8'h00}
                                           : ring_bytes - {curr - bnry, 8'h00};
    wire        room = (free_bytes >= 16'd1518);

    // ------------------------------------------------------------------ I/O stall
    // (a read beyond the programmed count doesn't wait: it returns a stale byte, as harmless as on
    // real hardware)
    assign io_wait = io_cs && dport && (io_we ? wpend : (cr[5:3] == 3'b001 && pre_want && !pre_valid));

    // ------------------------------------------------------------------ register reads
    always @* begin
        io_dout = 8'h00;
        if (dport)
            io_dout = pre_data;
        else if (rport)
            io_dout = 8'h00;
        else if (io_a[3:0] == 4'h0)
            io_dout = cr;
        else case (ps)
            2'd0: case (io_a[3:0])
                4'h3: io_dout = bnry;
                4'h4: io_dout = tsr;
                4'h7: io_dout = isr;
                4'h8: io_dout = rsar[7:0];
                4'h9: io_dout = rsar[15:8];
                4'hA: io_dout = 8'h50;          // RTL8029 ID bytes, as QEMU
                4'hB: io_dout = 8'h43;
                4'hC: io_dout = rsr;
                4'hF: io_dout = cntr2;
                default: io_dout = 8'h00;
            endcase
            2'd1: case (io_a[3:0])
                4'h1: io_dout = par[47:40];
                4'h2: io_dout = par[39:32];
                4'h3: io_dout = par[31:24];
                4'h4: io_dout = par[23:16];
                4'h5: io_dout = par[15:8];
                4'h6: io_dout = par[7:0];
                4'h7: io_dout = curr;
                4'h8: io_dout = mar[63:56];
                4'h9: io_dout = mar[55:48];
                4'hA: io_dout = mar[47:40];
                4'hB: io_dout = mar[39:32];
                4'hC: io_dout = mar[31:24];
                4'hD: io_dout = mar[23:16];
                4'hE: io_dout = mar[15:8];
                default: io_dout = mar[7:0];
            endcase
            2'd2: case (io_a[3:0])
                4'h1: io_dout = pstart;
                4'h2: io_dout = pstop;
                4'h4: io_dout = tpsr;
                4'hC: io_dout = rcr;
                4'hD: io_dout = tcr;
                4'hE: io_dout = dcr;
                4'hF: io_dout = imr;
                default: io_dout = 8'h00;
            endcase
            default: io_dout = 8'h00;
        endcase
    end

    // ------------------------------------------------------------------ the machine
    localparam M_IDLE = 2'd0, M_WAIT = 2'd1;
    localparam U_NONE = 3'd0, U_RXQ = 3'd1, U_HDR = 3'd2, U_WR = 3'd3, U_PRE = 3'd4, U_TX = 3'd5;
    reg [1:0] ms;
    reg [2:0] mu;                            // whose access is in flight
    reg       m_odd;                         // byte lane of that access

    wire [15:0] hdr_a = {rx_page, 6'd0, hdr_i};
    wire [7:0]  hdr_d = (hdr_i == 2'd0) ? (rx_phy ? 8'h21 : 8'h01) : (hdr_i == 2'd1) ? rx_next :
                        (hdr_i == 2'd2) ? rx_total[7:0] : rx_total[15:8];

    integer k;
    always @(posedge clk) begin
        tx_flush = 1'b0;
        if (rst || soft_rst) begin
            cr <= 8'h21; pstart <= 8'h40; pstop <= 8'h80; bnry <= 8'h4C; tpsr <= 8'h40;
            isr <= 8'h80; rcr <= 8'h00; tcr <= 8'h00; dcr <= 8'h00; imr <= 8'h00; curr <= 8'h4D;
            tsr <= 8'h00; rsr <= 8'h00; cntr2 <= 8'h00; tbcr <= 16'd0; rsar <= 16'd0; rbcr <= 16'd0;
            par <= MAC; mar <= 64'd0;
            pre_valid <= 1'b0; pre_want <= 1'b0; wpend <= 1'b0;
            rx_on <= 1'b0; rx_commit <= 1'b0; rq_w <= 2'd0; rq_r <= 2'd0; rq_n <= 3'd0;
            tx_on <= 1'b0; tf_w <= 3'd0; tf_r <= 3'd0; tf_n <= 4'd0; tx_gen <= 1'b0; m_gen <= 1'b0;
            // the memory port finishes an access in flight (the arbiter waits for its ack); a
            // soft reset only makes that access's result go nowhere
            if (rst) begin m_req <= 1'b0; ms <= M_IDLE; end
            mu <= U_NONE;
        end else begin
            // ---------------- ISA register writes and data port
            if (io_wr && !dport && !rport) begin
                if (io_a[3:0] == 4'h0) begin
                    cr <= io_din;
                    if (!io_din[0]) isr[7] <= 1'b0;            // leaving stop clears RST
                    if (io_din[0])  isr[7] <= 1'b1;
                    // remote read or write started
                    if (io_din[5:3] == 3'b001 || io_din[5:3] == 3'b010) begin
                        pre_valid <= 1'b0;
                        pre_want  <= (io_din[5:3] == 3'b001);
                        if (rbcr == 16'd0) isr[6] <= 1'b1;
                    end
                    if (io_din[5]) begin                          // abort/complete
                        pre_want <= 1'b0; pre_valid <= 1'b0;
                    end
                    // transmit
                    if (io_din[2] && io_din[1] && !io_din[0]) begin
                        if (tcr[2:1] != 2'b00 || tbcr == 16'd0) begin   // loopback: no send
                            tsr <= 8'h01; isr[1] <= 1'b1; cr[2] <= 1'b0;
                        end else begin
                            tx_on <= 1'b1; tx_addr <= {tpsr, 8'h00}; tx_left <= tbcr;
                            tx_fetched <= 16'd0; tx_total <= tbcr;
                            tx_flush = 1'b1;
                        end
                    end
                end else case (ps)
                    2'd0: case (io_a[3:0])
                        4'h1: pstart <= io_din;
                        4'h2: pstop  <= io_din;
                        4'h3: bnry   <= io_din;
                        4'h4: tpsr   <= io_din;
                        4'h5: tbcr[7:0]  <= io_din;
                        4'h6: tbcr[15:8] <= io_din;
                        4'h7: isr    <= isr & ~(io_din & 8'h7F);          // write 1 to clear
                        4'h8: rsar[7:0]  <= io_din;
                        4'h9: rsar[15:8] <= io_din;
                        4'hA: rbcr[7:0]  <= io_din;
                        4'hB: rbcr[15:8] <= io_din;
                        4'hC: rcr    <= io_din;
                        4'hD: tcr    <= io_din;
                        4'hE: dcr    <= io_din;
                        4'hF: imr    <= io_din;
                        default: ;
                    endcase
                    2'd1: case (io_a[3:0])
                        4'h1: par[47:40] <= io_din;
                        4'h2: par[39:32] <= io_din;
                        4'h3: par[31:24] <= io_din;
                        4'h4: par[23:16] <= io_din;
                        4'h5: par[15:8]  <= io_din;
                        4'h6: par[7:0]   <= io_din;
                        4'h7: curr       <= io_din;
                        4'h8: mar[63:56] <= io_din;
                        4'h9: mar[55:48] <= io_din;
                        4'hA: mar[47:40] <= io_din;
                        4'hB: mar[39:32] <= io_din;
                        4'hC: mar[31:24] <= io_din;
                        4'hD: mar[23:16] <= io_din;
                        4'hE: mar[15:8]  <= io_din;
                        default: mar[7:0] <= io_din;
                    endcase
                    default: ;
                endcase
            end
            // reset port: a read or a write resets the card (QEMU: ISR = RST). An unfinished
            // transmit is abandoned (its fetched bytes stay queued until the bridge takes them).
            if ((io_wr || io_rd) && rport) begin
                isr <= 8'h80; cr <= 8'h21; tx_on <= 1'b0;
                pre_want <= 1'b0; pre_valid <= 1'b0; rx_on <= 1'b0;
                tx_flush = 1'b1;
            end
            // data port read: take the prefetched byte, fetch the next
            if (io_rd && dport && cr[5:3] == 3'b001 && pre_valid) begin
                pre_valid <= 1'b0;
                rsar      <= adv(rsar, pstart, pstop);
                rbcr      <= rbcr - 16'd1;
                if (rbcr == 16'd1) begin isr[6] <= 1'b1; pre_want <= 1'b0; end
            end
            // data port write: post it
            if (io_wr && dport && cr[5:3] == 3'b010 && !wpend) begin
                wpend  <= 1'b1;
                w_addr <= rsar;
                w_data <= io_din;
                rsar   <= adv(rsar, pstart, pstop);
                rbcr   <= rbcr - 16'd1;
                if (rbcr == 16'd1) isr[6] <= 1'b1;
            end

            // ---------------- receive (cut-through from the link)
            if (rx_valid && rx_first) begin
                rx_on <= 1'b0;
                if (rx_data == 8'd2) begin
                    if (started && !rx_commit && room) begin
                        rx_on   <= 1'b1;
                        rx_page <= curr;
                        rx_addr <= {curr, 8'h04};
                        rx_cnt  <= 11'd0;
                    end else if (started)
                        cntr2 <= cntr2 + 8'd1;                      // missed
                end
            end else if (rx_valid && rx_on) begin
                if (rx_cnt == 11'd1516) rx_on <= 1'b0;             // too long: drop it
                else begin
                    if (rx_cnt < 11'd6) rx_dst <= {rx_dst[39:0], rx_data};
                    if (rx_cnt == 11'd0) rx_phy <= rx_data[0];
                    rx_cnt  <= rx_cnt + 11'd1;
                    rx_addr <= adv(rx_addr, pstart, pstop);
                    // (the queue can't fill: a byte arrives every ~200 clocks)
                    rq_d[rq_w] <= rx_data;
                    rq_a[rq_w] <= rx_addr;
                    rq_w <= rq_w + 2'd1;
                end
            end
            if (rx_end) begin
                if (rx_on && rx_good && rx_cnt >= 11'd16 &&
                    (rcr[4] || rx_dst == par || (rx_dst == 48'hFFFFFFFFFFFF && rcr[2]))) begin
                    // count: data (without the 2 link CRC bytes), at least 60, plus the header
                    rx_total  <= ((rx_cnt - 11'd2) < 11'd60 ? 16'd64 : {5'd0, rx_cnt - 11'd2} + 16'd4);
                    rx_commit <= 1'b1;
                    hdr_i     <= 2'd0;
                end
                rx_on <= 1'b0;
            end
            // next page: start + ceil((count + 4) / 256), wrapped (QEMU)
            begin : nextpage
                reg [8:0] np;
                np = {1'b0, rx_page} + ((rx_total + 16'd4 + 16'd255) >> 8);
                rx_next <= (np >= {1'b0, pstop}) ? np - {1'b0, pstop} + {1'b0, pstart} : np[7:0];
            end

            // ---------------- the memory port: one access at a time
            case (ms)
                M_IDLE: begin
                    mu <= U_NONE;
                    if (rq_n != 3'd0) begin                         // receive bytes first
                        mu <= U_RXQ; m_we <= 1'b1;
                        m_addr  <= MEM_BASE + {9'd0, rq_a[rq_r][15:1]};
                        m_odd   <= rq_a[rq_r][0];
                        m_wdata <= {rq_d[rq_r], rq_d[rq_r]};
                        m_be    <= rq_a[rq_r][0] ? 2'b10 : 2'b01;
                        m_req <= 1'b1; ms <= M_WAIT;
                    end else if (rx_commit) begin                    // then the header
                        mu <= U_HDR; m_we <= 1'b1;
                        m_addr  <= MEM_BASE + {9'd0, hdr_a[15:1]};
                        m_wdata <= {hdr_d, hdr_d};
                        m_be    <= hdr_a[0] ? 2'b10 : 2'b01;
                        m_req <= 1'b1; ms <= M_WAIT;
                    end else if (wpend) begin                        // remote DMA write
                        mu <= U_WR; m_we <= 1'b1;
                        m_addr  <= MEM_BASE + {9'd0, w_addr[15:1]};
                        m_wdata <= {w_data, w_data};
                        m_be    <= w_addr[0] ? 2'b10 : 2'b01;
                        m_req <= 1'b1; ms <= M_WAIT;
                    end else if (pre_want && !pre_valid) begin       // remote DMA read
                        if (rsar[15:5] == 11'd0) begin               // the PROM
                            pre_data  <= prom(rsar[4:0], MAC);
                            pre_valid <= 1'b1;
                        end else begin
                            mu <= U_PRE; m_we <= 1'b0;
                            m_addr <= MEM_BASE + {9'd0, rsar[15:1]};
                            m_odd  <= rsar[0];
                            m_be   <= rsar[0] ? 2'b10 : 2'b01;
                            m_req <= 1'b1; ms <= M_WAIT;
                        end
                    end else if (tx_on && tf_n < 4'd7 && tx_fetched != tx_total) begin
                        mu <= U_TX; m_we <= 1'b0; m_gen <= tx_gen;
                        m_addr <= MEM_BASE + {9'd0, tx_addr[15:1]};
                        m_odd  <= tx_addr[0];
                        m_be   <= tx_addr[0] ? 2'b10 : 2'b01;
                        m_req <= 1'b1; ms <= M_WAIT;
                    end
                end
                M_WAIT:
                    if (m_ack) begin
                        m_req <= 1'b0;
                        ms    <= M_IDLE;
                        case (mu)
                            U_RXQ: rq_r <= rq_r + 2'd1;
                            U_HDR: begin
                                hdr_i <= hdr_i + 2'd1;
                                if (hdr_i == 2'd3) begin             // committed
                                    rx_commit <= 1'b0;
                                    curr      <= rx_next;
                                    rsr       <= 8'h01;
                                    isr[0]    <= 1'b1;
                                end
                            end
                            U_WR:  wpend <= 1'b0;
                            U_PRE: if (pre_want && !pre_valid) begin
                                pre_data  <= m_odd ? m_rdata[15:8] : m_rdata[7:0];
                                pre_valid <= 1'b1;
                            end
                            U_TX: if (m_gen == tx_gen && !tx_flush) begin
                                tf_d[tf_w] <= m_odd ? m_rdata[15:8] : m_rdata[7:0];
                                tf_w       <= tf_w + 3'd1;
                                tx_addr    <= tx_addr + 16'd1;          // (no wrap for transmit)
                                tx_fetched <= tx_fetched + 16'd1;
                            end
                            default: ;
                        endcase
                    end
                default: ms <= M_IDLE;
            endcase

            // receive queue count
            case ({rx_valid && rx_on && !rx_first && rx_cnt != 11'd1516,
                   ms == M_WAIT && m_ack && mu == U_RXQ})
                2'b10: rq_n <= rq_n + 3'd1;
                2'b01: rq_n <= rq_n - 3'd1;
                default: ;
            endcase

            // transmit: the bridge takes bytes
            begin : txcount
                reg add, take;
                add  = (ms == M_WAIT && m_ack && mu == U_TX && m_gen == tx_gen && !tx_flush);
                take = tx_pop && tf_n != 4'd0 && !tx_flush && !tx_abort;
                if (tx_flush) begin
                    tf_r <= tf_w; tf_n <= 4'd0; tx_gen <= ~tx_gen;
                end else if (take) begin
                    tf_r    <= tf_r + 3'd1;
                    tx_left <= tx_left - 16'd1;
                    if (tx_left == 16'd1 && tx_on) begin            // the last byte: sent
                        tx_on <= 1'b0; tsr <= 8'h01; isr[1] <= 1'b1; cr[2] <= 1'b0;
                    end
                end
                if (!tx_flush) tf_n <= tf_n + (add ? 4'd1 : 4'd0) - (take ? 4'd1 : 4'd0);
            end
        end
    end
endmodule
