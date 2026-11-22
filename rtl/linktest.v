// M0 link test: find the ESP-01S UART on pins 236-239, then echo every byte it sends.
//
// Why it searches: schematic p.17 puts the ESP on 236 (FPGA TX) / 237 (FPGA RX), but
// onechipbook-dev/06-uart used 238/239, and this board's labels have been wrong before. So all four
// pins start as inputs (each has a 10k pull-down) and the design only ever drives a pin after it
// has found the ESP's TXD, which is the one line that idles high or toggles. Then it drives that
// pin's pair partner (236<->237, 238<->239) as its own TX. A pin the ESP drives is never driven.
//
// Detection, whichever comes first:
//   level:    exactly one pin high, the other three low, unchanged for 2^LEVEL_LOG2 cycles (65 ms)
//   activity: one pin shows 2^EDGE_LOG2 (16) falling edges, e.g. the ESP's boot or banner text
//   (The activity rule covers an ESP RXD pull-up beating the 10k pull-down, or a USB device
//    holding a USB-A line high, either of which defeats the level rule.)
// The choice is latched until reset (FN+R or reconfiguration).
//
// After detection: 8N1 at 115200, every good byte echoed through a 512-byte FIFO, plus one
// status line:
//   "\r\nonechip8088 linktest v1 rx=237 tx=236 div=022f trial=0 bytes=00000000 ferr=0000 ovf=0000\r\n"
// bytes, ferr and ovf count good bytes, framing errors and FIFO overflows (hex, wrapping).
//
// In-band commands are the magic F5 0C 88, then:
//   'S'          send a status line (and commit a baud trial, see below)
//   'Z'          zero the counters and the error LED, then send a status line
//   'B' hi lo    switch to bit period {hi,lo} clocks (>= 16) once the echo of this command
//                has gone out. That starts a trial: if no 'S' or 'Z' arrives at the new rate
//                within 2^TRIAL_LOG2 cycles (4.2 s), it reverts to the last committed rate and
//                sends a status line there. A bad baud setting can't strand the link.
// Command bytes are echoed like any others. host/linktest.py drives all of this.
//
// LEDs (assumed active-high):
//   LED0-3  before detection: live level of pins 236..239. After: which pin is the ESP's TXD.
//   LED4    detected (link up)
//   LED5    RX activity in the last 65 ms
//   LED6    TX activity in the last 65 ms
//   LED7    sticky error: a framing error or FIFO overflow since reset or 'Z'
//   LED9    heartbeat, about 1 Hz
module linktest #(
    parameter [15:0] DIV_BOOT   = 16'd559,  // 64,431,810 / 559 = 115,262 baud (+0.05%)
    parameter        LEVEL_LOG2 = 22,
    parameter        EDGE_LOG2  = 4,
    parameter        TRIAL_LOG2 = 28,
    parameter        ACT_LOG2   = 22,       // activity LED window, 65 ms
    parameter        BEAT_LOG2  = 25        // LED9 half-period, 0.52 s (must exceed ACT_LOG2)
) (
    input  wire       clk_21m,              // PIN_28, 21.47727 MHz
    input  wire       fnr_n,                // PIN_153, FN+R from the keyboard MCU, active low
    inout  wire [3:0] link_io,              // PIN_236..239
    output wire [7:0] led,                  // PIN_43..50
    output wire       led9                  // PIN_240
);
    localparam [7:0] MAGIC0     = 8'hF5;
    localparam [7:0] MAGIC1     = 8'h0C;
    localparam [7:0] MAGIC2     = 8'h88;
    localparam [7:0] CMD_STATUS = "S";
    localparam [7:0] CMD_ZERO   = "Z";
    localparam [7:0] CMD_BAUD   = "B";
    localparam [15:0] DIV_MIN   = 16'd16;   // uart_rx needs at least this many cycles per bit

    // ------------------------------------------------------------------------------------------
    // Clock and reset
    // ------------------------------------------------------------------------------------------
    wire clk;
    wire pll_locked;

    sys_pll pll (
        .inclk0 (clk_21m),
        .c0     (clk),
        .locked (pll_locked)
    );

    // Asserts asynchronously (PLL unlocked or FN+R held), releases synchronously.
    wire      arst_n = pll_locked & fnr_n;
    reg [1:0] rst_pipe;
    always @(posedge clk or negedge arst_n) begin
        if (!arst_n)
            rst_pipe <= 2'b11;
        else
            rst_pipe <= {rst_pipe[0], 1'b0};
    end
    wire rst = rst_pipe[1];

    // ------------------------------------------------------------------------------------------
    // Pin detection
    // ------------------------------------------------------------------------------------------
    reg [3:0] lv_s, lv, lv_d;               // synchronized pin levels; lv_d is lv one cycle ago
    always @(posedge clk) begin
        lv_s <= link_io;
        lv   <= lv_s;
    end

    wire       lv_onehot = (lv == 4'b0001) || (lv == 4'b0010) ||
                           (lv == 4'b0100) || (lv == 4'b1000);
    wire [1:0] lv_idx    = lv[1] ? 2'd1 : lv[2] ? 2'd2 : lv[3] ? 2'd3 : 2'd0;
    wire [3:0] fall      = lv_d & ~lv;

    reg                picked;
    reg [1:0]          rx_sel;              // index of the pin wired to the ESP's TXD
    wire [1:0]         tx_sel = rx_sel ^ 2'd1;
    reg [LEVEL_LOG2:0] lvl_cnt;
    reg [EDGE_LOG2:0]  ecnt0, ecnt1, ecnt2, ecnt3;

    always @(posedge clk) begin
        if (rst) begin
            lv_d    <= 4'b0000;
            picked  <= 1'b0;
            rx_sel  <= 2'd0;
            lvl_cnt <= {(LEVEL_LOG2+1){1'b0}};
            ecnt0   <= {(EDGE_LOG2+1){1'b0}};
            ecnt1   <= {(EDGE_LOG2+1){1'b0}};
            ecnt2   <= {(EDGE_LOG2+1){1'b0}};
            ecnt3   <= {(EDGE_LOG2+1){1'b0}};
        end else begin
            lv_d <= lv;
            if (!picked) begin
                // Level rule.
                if (lv_onehot && lv == lv_d) begin
                    lvl_cnt <= lvl_cnt + 1'b1;
                    if (lvl_cnt[LEVEL_LOG2]) begin
                        picked <= 1'b1;
                        rx_sel <= lv_idx;
                    end
                end else
                    lvl_cnt <= {(LEVEL_LOG2+1){1'b0}};

                // Activity rule (written second, so it wins a tie).
                if (fall[0]) ecnt0 <= ecnt0 + 1'b1;
                if (fall[1]) ecnt1 <= ecnt1 + 1'b1;
                if (fall[2]) ecnt2 <= ecnt2 + 1'b1;
                if (fall[3]) ecnt3 <= ecnt3 + 1'b1;
                if (ecnt0[EDGE_LOG2]) begin picked <= 1'b1; rx_sel <= 2'd0; end
                if (ecnt1[EDGE_LOG2]) begin picked <= 1'b1; rx_sel <= 2'd1; end
                if (ecnt2[EDGE_LOG2]) begin picked <= 1'b1; rx_sel <= 2'd2; end
                if (ecnt3[EDGE_LOG2]) begin picked <= 1'b1; rx_sel <= 2'd3; end
            end
        end
    end

    // Only the detected TX pin is ever driven; the other three stay inputs.
    wire txd;
    assign link_io[0] = (picked && tx_sel == 2'd0) ? txd : 1'bz;
    assign link_io[1] = (picked && tx_sel == 2'd1) ? txd : 1'bz;
    assign link_io[2] = (picked && tx_sel == 2'd2) ? txd : 1'bz;
    assign link_io[3] = (picked && tx_sel == 2'd3) ? txd : 1'bz;

    wire rxd = picked ? link_io[rx_sel] : 1'b1;

    // ------------------------------------------------------------------------------------------
    // UART and echo FIFO
    // ------------------------------------------------------------------------------------------
    reg  [15:0] div;                        // current bit period, shared by RX and TX
    wire [7:0]  rx_data;
    wire        rx_valid;
    wire        rx_ferr;

    uart_rx urx (
        .clk   (clk),
        .rst   (rst),
        .div   (div),
        .rxd   (rxd),
        .data  (rx_data),
        .valid (rx_valid),
        .ferr  (rx_ferr)
    );

    reg  [7:0] tx_data;
    reg        tx_valid;
    wire       tx_ready;
    wire       tx_busy;

    uart_tx utx (
        .clk      (clk),
        .rst      (rst),
        .div      (div),
        .in_data  (tx_data),
        .in_valid (tx_valid),
        .in_ready (tx_ready),
        .txd      (txd),
        .busy     (tx_busy)
    );

    localparam A_IDLE = 2'd0;
    localparam A_FIFO = 2'd1;               // FIFO read issued; its data is valid this cycle
    localparam A_MSG  = 2'd2;               // sending the status line

    reg  [1:0] arb;
    reg        msg_pend;                    // a status line is wanted
    wire       fifo_empty;
    wire       fifo_full;
    wire [7:0] fifo_q;

    // A status line waits for the FIFO to drain, so it never lands in the middle of an echo.
    wire msg_go  = (arb == A_IDLE) && !tx_valid && msg_pend && fifo_empty;
    wire fifo_rd = (arb == A_IDLE) && !tx_valid && !fifo_empty;
    wire ovf     = rx_valid && fifo_full;

    fifo_sync #(.DW(8), .AW(9)) echo_fifo (
        .clk   (clk),
        .rst   (rst),
        .wr    (rx_valid),
        .wdata (rx_data),
        .rd    (fifo_rd),
        .rdata (fifo_q),
        .empty (fifo_empty),
        .full  (fifo_full),
        .count ()
    );

    // ------------------------------------------------------------------------------------------
    // Status line
    // ------------------------------------------------------------------------------------------
    localparam MSG_LEN = 92;
    localparam [8*MSG_LEN-1:0] MSG_TEXT = {8'h0D, 8'h0A,
        "onechip8088 linktest v1 rx=23R tx=23T div=DDDD trial=P bytes=BBBBBBBB ferr=FFFF ovf=OOOO",
        8'h0D, 8'h0A};

    function [7:0] tmpl_char;
        input [6:0] i;
        integer k;
        begin
            tmpl_char = 8'h20;
            for (k = 0; k < MSG_LEN; k = k + 1)
                if (i == k)
                    tmpl_char = MSG_TEXT[8*(MSG_LEN-1-k) +: 8];
        end
    endfunction

    function [7:0] hexc;
        input [3:0] n;
        hexc = (n < 4'd10) ? (8'h30 + {4'd0, n}) : (8'h57 + {4'd0, n});   // 0-9, a-f
    endfunction

    reg [6:0]  msg_idx;
    reg [31:0] rx_bytes,   snap_bytes;
    reg [15:0] ferr_cnt,   snap_ferr;
    reg [15:0] ovf_cnt,    snap_ovf;
    reg        trial;
    reg [7:0]  msg_ch;

    // Placeholder letters in MSG_TEXT are replaced here; positions come from the template above.
    always @* begin
        msg_ch = tmpl_char(msg_idx);
        case (msg_idx)
            7'd31: msg_ch = 8'h36 + {6'd0, rx_sel};      // rx=23R
            7'd38: msg_ch = 8'h36 + {6'd0, tx_sel};      // tx=23T
            7'd44: msg_ch = hexc(div[15:12]);
            7'd45: msg_ch = hexc(div[11:8]);
            7'd46: msg_ch = hexc(div[7:4]);
            7'd47: msg_ch = hexc(div[3:0]);
            7'd55: msg_ch = 8'h30 + {7'd0, trial};
            7'd63: msg_ch = hexc(snap_bytes[31:28]);
            7'd64: msg_ch = hexc(snap_bytes[27:24]);
            7'd65: msg_ch = hexc(snap_bytes[23:20]);
            7'd66: msg_ch = hexc(snap_bytes[19:16]);
            7'd67: msg_ch = hexc(snap_bytes[15:12]);
            7'd68: msg_ch = hexc(snap_bytes[11:8]);
            7'd69: msg_ch = hexc(snap_bytes[7:4]);
            7'd70: msg_ch = hexc(snap_bytes[3:0]);
            7'd77: msg_ch = hexc(snap_ferr[15:12]);
            7'd78: msg_ch = hexc(snap_ferr[11:8]);
            7'd79: msg_ch = hexc(snap_ferr[7:4]);
            7'd80: msg_ch = hexc(snap_ferr[3:0]);
            7'd86: msg_ch = hexc(snap_ovf[15:12]);
            7'd87: msg_ch = hexc(snap_ovf[11:8]);
            7'd88: msg_ch = hexc(snap_ovf[7:4]);
            7'd89: msg_ch = hexc(snap_ovf[3:0]);
            default: ;
        endcase
    end

    // ------------------------------------------------------------------------------------------
    // TX arbiter: status line first (only when the FIFO is empty), otherwise echo
    // ------------------------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            arb        <= A_IDLE;
            tx_valid   <= 1'b0;
            tx_data    <= 8'h00;
            msg_idx    <= 7'd0;
            snap_bytes <= 32'd0;
            snap_ferr  <= 16'd0;
            snap_ovf   <= 16'd0;
        end else begin
            if (tx_valid && tx_ready)
                tx_valid <= 1'b0;

            case (arb)
                A_IDLE:
                    if (msg_go) begin
                        msg_idx    <= 7'd0;
                        snap_bytes <= rx_bytes;
                        snap_ferr  <= ferr_cnt;
                        snap_ovf   <= ovf_cnt;
                        arb        <= A_MSG;
                    end else if (fifo_rd)
                        arb <= A_FIFO;

                A_FIFO: begin
                    tx_data  <= fifo_q;
                    tx_valid <= 1'b1;
                    arb      <= A_IDLE;
                end

                A_MSG:
                    if (!tx_valid) begin
                        tx_data  <= msg_ch;
                        tx_valid <= 1'b1;
                        msg_idx  <= msg_idx + 7'd1;
                        if (msg_idx == MSG_LEN - 1)
                            arb <= A_IDLE;
                    end

                default:
                    arb <= A_IDLE;
            endcase
        end
    end

    // ------------------------------------------------------------------------------------------
    // Commands, counters, baud trial
    // ------------------------------------------------------------------------------------------
    reg [2:0]  pst;                         // parser: 0-2 magic, 3 command, 4-5 'B' arguments
    reg [7:0]  arg_hi;
    reg [15:0] div_ok;                      // last committed bit period
    reg [15:0] div_new;
    reg        apply_pend;
    reg [TRIAL_LOG2:0] trial_cnt;
    reg        err_seen;
    reg        picked_d;

    wire        cmd_byte   = rx_valid && (pst == 3'd3);
    wire        cmd_status = cmd_byte && (rx_data == CMD_STATUS || rx_data == CMD_ZERO);
    wire        cmd_zero   = cmd_byte && (rx_data == CMD_ZERO);
    wire        cmd_baud   = rx_valid && (pst == 3'd5);
    wire [15:0] baud_arg   = {arg_hi, rx_data};
    wire        line_idle  = (arb == A_IDLE) && !tx_valid && !tx_busy;

    always @(posedge clk) begin
        if (rst) begin
            pst        <= 3'd0;
            arg_hi     <= 8'h00;
            div        <= DIV_BOOT;
            div_ok     <= DIV_BOOT;
            div_new    <= DIV_BOOT;
            apply_pend <= 1'b0;
            trial      <= 1'b0;
            trial_cnt  <= {(TRIAL_LOG2+1){1'b0}};
            rx_bytes   <= 32'd0;
            ferr_cnt   <= 16'd0;
            ovf_cnt    <= 16'd0;
            err_seen   <= 1'b0;
            msg_pend   <= 1'b0;
            picked_d   <= 1'b0;
        end else begin
            picked_d <= picked;

            // Status-line requests. A request in the same cycle as msg_go wins (a second line).
            if (msg_go)
                msg_pend <= 1'b0;
            if ((picked && !picked_d) || cmd_status)
                msg_pend <= 1'b1;

            // Counters.
            if (rx_valid)
                rx_bytes <= rx_bytes + 32'd1;
            if (rx_ferr) begin
                ferr_cnt <= ferr_cnt + 16'd1;
                err_seen <= 1'b1;
            end
            if (ovf) begin
                ovf_cnt  <= ovf_cnt + 16'd1;
                err_seen <= 1'b1;
            end
            if (cmd_zero) begin
                rx_bytes <= 32'd0;
                ferr_cnt <= 16'd0;
                ovf_cnt  <= 16'd0;
                err_seen <= 1'b0;
            end

            // Parser. F5 doesn't appear later in the magic, so a mismatch only needs to check
            // whether the byte restarts it.
            if (rx_valid) begin
                case (pst)
                    3'd0: pst <= (rx_data == MAGIC0) ? 3'd1 : 3'd0;
                    3'd1: pst <= (rx_data == MAGIC1) ? 3'd2 : (rx_data == MAGIC0) ? 3'd1 : 3'd0;
                    3'd2: pst <= (rx_data == MAGIC2) ? 3'd3 : (rx_data == MAGIC0) ? 3'd1 : 3'd0;
                    3'd3: pst <= (rx_data == CMD_BAUD) ? 3'd4 : (rx_data == MAGIC0) ? 3'd1 : 3'd0;
                    3'd4: begin
                        arg_hi <= rx_data;
                        pst    <= 3'd5;
                    end
                    default: pst <= 3'd0;           // 5: low argument byte, handled below
                endcase
            end

            if (cmd_baud && baud_arg >= DIV_MIN) begin
                div_new    <= baud_arg;
                apply_pend <= 1'b1;
            end

            // Baud switching. Commit has priority so it can never race the timeout.
            if (cmd_status && trial) begin
                div_ok <= div;
                trial  <= 1'b0;
            end else if (apply_pend && line_idle && fifo_empty && !msg_pend) begin
                div        <= div_new;
                trial      <= 1'b1;
                trial_cnt  <= {(TRIAL_LOG2+1){1'b0}};
                apply_pend <= 1'b0;
            end else if (trial) begin
                if (!trial_cnt[TRIAL_LOG2])
                    trial_cnt <= trial_cnt + 1'b1;
                else if (line_idle) begin
                    div      <= div_ok;
                    trial    <= 1'b0;
                    msg_pend <= 1'b1;
                end
            end
        end
    end

    // ------------------------------------------------------------------------------------------
    // LEDs
    // ------------------------------------------------------------------------------------------
    reg [BEAT_LOG2:0] beat;
    reg               rx_seen, tx_seen, rx_led, tx_led;
    wire              win_end = &beat[ACT_LOG2-1:0];

    always @(posedge clk) begin
        if (rst) begin
            beat    <= {(BEAT_LOG2+1){1'b0}};
            rx_seen <= 1'b0;
            tx_seen <= 1'b0;
            rx_led  <= 1'b0;
            tx_led  <= 1'b0;
        end else begin
            beat <= beat + 1'b1;
            if (rx_valid || rx_ferr)
                rx_seen <= 1'b1;
            if (tx_valid && tx_ready)
                tx_seen <= 1'b1;
            if (win_end) begin
                rx_led  <= rx_seen;
                tx_led  <= tx_seen;
                rx_seen <= 1'b0;
                tx_seen <= 1'b0;
            end
        end
    end

    assign led  = {err_seen, tx_led, rx_led, picked, picked ? (4'b0001 << rx_sel) : lv};
    assign led9 = beat[BEAT_LOG2];
endmodule
