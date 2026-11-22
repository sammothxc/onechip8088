// Testbench for rtl/linktest.v. Models the ESP-01S on the schematic's pins (TXD -> 237, RXD <- 236)
// with 10k pull-downs on all four candidate pins, then checks:
//   1. pin detection (level rule) and the boot status line
//   2. byte-exact echo at 115200
//   3. 'S' status counters
//   4. 'B' baud switch to div 70 (~920 kbaud) committed by 'S'
//   5. echo at the new rate
//   6. a 'B' trial the "ESP" never follows: timeout, revert, status line at the old rate
//   7. framing-error counting, then 'Z'
// Timeouts are shortened via parameters. Run: make -C sim linktest
`timescale 1ns/1ps
module tb_linktest;
    localparam MSG_LEN = 92;

    reg clk = 1'b0;
    always #7.76 clk = ~clk;                // ~64.43 MHz

    reg        fnr_n = 1'b1;
    wire [3:0] link_io;
    wire [7:0] led;
    wire       led9;

    pulldown pd0 (link_io[0]);
    pulldown pd1 (link_io[1]);
    pulldown pd2 (link_io[2]);
    pulldown pd3 (link_io[3]);

    // ESP model: TXD on 237 (index 1), RXD on 236 (index 0).
    reg  esp_txd_en = 1'b0;                 // ESP held in reset at first: pin floats (pulled low)
    reg  esp_txd    = 1'b1;
    assign link_io[1] = esp_txd_en ? esp_txd : 1'bz;
    wire esp_rxd = link_io[0];

    linktest #(
        .LEVEL_LOG2 (8),
        .EDGE_LOG2  (4),
        .TRIAL_LOG2 (16),
        .ACT_LOG2   (6),
        .BEAT_LOG2  (8)
    ) dut (
        .clk_21m (clk),
        .fnr_n   (fnr_n),
        .link_io (link_io),
        .led     (led),
        .led9    (led9)
    );

    integer errors  = 0;
    integer tb_div  = 559;                  // the "ESP" side's bit period, in clk cycles
    integer good_tx = 0;                    // good bytes the DUT should have counted

    // ---------------------------------------------------------------- receiver (ESP RXD)
    reg [7:0] rxbuf [0:8191];
    integer   rx_n = 0;
    integer   ri;
    reg [7:0] rb;

    initial begin
        wait (dut.picked === 1'b1);
        forever begin
            @(negedge esp_rxd);
            repeat (tb_div / 2) @(posedge clk);
            if (esp_rxd === 1'b0) begin
                for (ri = 0; ri < 8; ri = ri + 1) begin
                    repeat (tb_div) @(posedge clk);
                    rb[ri] = esp_rxd;
                end
                repeat (tb_div) @(posedge clk);
                if (esp_rxd !== 1'b1) begin
                    $display("FAIL: bad stop bit from DUT at byte %0d", rx_n);
                    errors = errors + 1;
                end
                rxbuf[rx_n] = rb;
                rx_n = rx_n + 1;
            end
        end
    end

    // ---------------------------------------------------------------- sender (ESP TXD)
    task send_frame(input [7:0] v, input stop);
        integer j;
        begin
            esp_txd = 1'b0;
            repeat (tb_div) @(posedge clk);
            for (j = 0; j < 8; j = j + 1) begin
                esp_txd = v[j];
                repeat (tb_div) @(posedge clk);
            end
            esp_txd = stop;
            repeat (tb_div) @(posedge clk);
            esp_txd = 1'b1;
            if (!stop) repeat (tb_div) @(posedge clk);
        end
    endtask

    task send_byte(input [7:0] v);
        begin
            send_frame(v, 1'b1);
            good_tx = good_tx + 1;
        end
    endtask

    task send_cmd(input [7:0] c);
        begin
            send_byte(8'hF5); send_byte(8'h0C); send_byte(8'h88); send_byte(c);
        end
    endtask

    task wait_rx(input integer n, input integer max_cycles);
        integer t;
        begin
            t = 0;
            while (rx_n < n && t < max_cycles) begin
                @(posedge clk);
                t = t + 1;
            end
            if (rx_n < n) begin
                $display("FAIL: timeout waiting for %0d bytes (have %0d)", n, rx_n);
                errors = errors + 1;
            end
        end
    endtask

    // Compare MSG_LEN received bytes starting at rxbuf[at] with the expected status line.
    task check_status(input integer at, input [15:0] div, input trial,
                      input [31:0] bytes, input [15:0] ferr, input [15:0] ovf);
        reg [8*MSG_LEN-1:0] exp;
        integer k;
        reg bad;
        begin
            $sformat(exp, "%c%conechip8088 linktest v1 rx=237 tx=236 div=%04h trial=%0d bytes=%08h ferr=%04h ovf=%04h%c%c",
                     8'h0D, 8'h0A, div, trial, bytes, ferr, ovf, 8'h0D, 8'h0A);
            bad = 1'b0;
            for (k = 0; k < MSG_LEN; k = k + 1)
                if (rxbuf[at + k] !== exp[8*(MSG_LEN-1-k) +: 8])
                    bad = 1'b1;
            $write("  got: ");
            for (k = 2; k < MSG_LEN - 2; k = k + 1)
                $write("%c", rxbuf[at + k]);
            $write("\n");
            if (bad) begin
                $display("  exp: %s", exp[8*(MSG_LEN-2)-1:16]);
                $display("FAIL: status line mismatch");
                errors = errors + 1;
            end
        end
    endtask

    task check_echo(input integer at, input integer n, input integer seed);
        integer k;
        integer bad;
        begin
            bad = 0;
            for (k = 0; k < n; k = k + 1)
                if (rxbuf[at + k] !== pattern(seed, k))
                    bad = bad + 1;
            if (bad != 0) begin
                $display("FAIL: %0d of %0d echoed bytes wrong", bad, n);
                errors = errors + 1;
            end else
                $display("  echo ok: %0d bytes", n);
        end
    endtask

    function [7:0] pattern(input integer seed, input integer k);
        pattern = (seed == 0) ? k[7:0] : (k * 37 + seed);
    endfunction

    // ---------------------------------------------------------------- the test
    integer mark;
    integer k;

    initial begin
        if ($test$plusargs("vcd")) begin
            $dumpfile("build/linktest.vcd");
            $dumpvars(0, tb_linktest);
        end

        #50  fnr_n = 1'b0;                  // FN+R held at power-up
        #500 fnr_n = 1'b1;
        repeat (2000) @(posedge clk);
        esp_txd_en = 1'b1;                  // ESP boots: TXD idles high

        $display("1. detection + boot status line");
        wait_rx(MSG_LEN, 1_000_000);
        if (dut.rx_sel !== 2'd1 || dut.picked !== 1'b1) begin
            $display("FAIL: picked=%b rx_sel=%0d, expected rx=237", dut.picked, dut.rx_sel);
            errors = errors + 1;
        end
        if (link_io[2] !== 1'b0 || link_io[3] !== 1'b0) begin
            $display("FAIL: an unused candidate pin is being driven");
            errors = errors + 1;
        end
        check_status(0, 16'h022F, 1'b0, 0, 0, 0);

        $display("2. echo 300 bytes at div 559");
        mark = rx_n;
        for (k = 0; k < 300; k = k + 1)
            send_byte(pattern(0, k));
        wait_rx(mark + 300, 20 * 559);
        check_echo(mark, 300, 0);

        $display("3. status");
        mark = rx_n;
        send_cmd("S");
        wait_rx(mark + 4 + MSG_LEN, 120 * 10 * 559);
        check_status(mark + 4, 16'h022F, 1'b0, good_tx, 0, 0);

        $display("4. baud trial to div 70, committed");
        mark = rx_n;
        send_cmd("B"); send_byte(8'h00); send_byte(8'h46);
        wait_rx(mark + 6, 20 * 10 * 559);
        repeat (2 * 559) @(posedge clk);    // the DUT's stop bit ends after our sample point
        if (dut.div !== 16'd70 || dut.trial !== 1'b1) begin
            $display("FAIL: div=%0d trial=%b after 'B', expected 70 / 1", dut.div, dut.trial);
            errors = errors + 1;
        end
        tb_div = 70;
        mark = rx_n;
        send_cmd("S");
        wait_rx(mark + 4 + MSG_LEN, 120 * 10 * 70);
        check_status(mark + 4, 16'h0046, 1'b0, good_tx, 0, 0);

        $display("5. echo 200 bytes at div 70");
        mark = rx_n;
        for (k = 0; k < 200; k = k + 1)
            send_byte(pattern(3, k));
        wait_rx(mark + 200, 20 * 70 * 10);
        check_echo(mark, 200, 3);

        $display("6. baud trial to div 32 that the ESP never follows: revert");
        mark = rx_n;
        send_cmd("B"); send_byte(8'h00); send_byte(8'h20);
        wait_rx(mark + 6, 20 * 10 * 70);
        repeat (2 * 70) @(posedge clk);
        if (dut.div !== 16'd32) begin
            $display("FAIL: div=%0d during trial, expected 32", dut.div);
            errors = errors + 1;
        end
        mark = rx_n;
        wait_rx(mark + MSG_LEN, (1 << 16) + 120 * 10 * 70);
        check_status(mark, 16'h0046, 1'b0, good_tx, 0, 0);

        $display("7. framing error, then 'Z'");
        send_frame(8'h55, 1'b0);            // stop bit low
        mark = rx_n;
        send_cmd("S");
        wait_rx(mark + 4 + MSG_LEN, 120 * 10 * 70);
        check_status(mark + 4, 16'h0046, 1'b0, good_tx, 1, 0);
        if (led[7] !== 1'b1) begin
            $display("FAIL: error LED not lit after a framing error");
            errors = errors + 1;
        end
        mark = rx_n;
        send_cmd("Z");
        wait_rx(mark + 4 + MSG_LEN, 120 * 10 * 70);
        check_status(mark + 4, 16'h0046, 1'b0, 0, 0, 0);
        if (led[7] !== 1'b0) begin
            $display("FAIL: error LED still lit after 'Z'");
            errors = errors + 1;
        end

        if (errors == 0)
            $display("PASS");
        else
            $display("FAILED: %0d error(s)", errors);
        $finish;
    end

    initial begin
        #400_000_000;
        $display("FAIL: global timeout");
        $finish;
    end
endmodule
