// Testbench for rtl/probe.v: the host side of docs/link-protocol.md over the UART pins, against
// sim/sdram_model.v. Checks:
//   1. PING (magic, SDRAM ready)
//   2. WRITE 19 bytes at an odd address, READ 23 bytes around them (byte masking, word split)
//   3. WRITE bytes that need SLIP escaping (C0, DB), read back
//   4. MEMTEST over 3000 words across a row boundary: 0 errors
//   5. a frame with a bad CRC: no answer, bad-frame LED on
//   6. bad length and unknown opcode: error statuses
//   7. BAUD to div 43, then PING at the new rate commits it
//   8. BAUD to div 21 that the "ESP" never follows: revert after the trial timeout
//   9. VRAM (space 1) and video registers (space 2): write, read back; the power-up test card
//  10. pixels: cell 0 = 'A' white on blue, compared against the font bitmap on the VGA outputs
//  11. SPI: bytes out/in with CS, skip mode (wait for a non-FF byte), skip timeout
//  12. board registers: PS/2 bytes through the keyboard FIFO, DIP switches, LED modes, POST code
// Plus: the SDRAM model must report zero protocol or timing violations, and refresh must run.
`timescale 1ns/1ps
module tb_probe;
    reg clk = 1'b0;
    always #11.64 clk = ~clk;               // 42.95 MHz

    reg  fnr_n = 1'b1;
    reg  host_txd = 1'b1;                   // ESP TXD -> FPGA
    wire fpga_txd;
    wire [7:0] led;
    wire led9;
    wire [5:0] vr, vg, vb;
    wire       vhs, vvs;
    wire       sd_clk, sd_mosi, sd_cs_n;
    reg        sd_miso = 1'b1;
    reg        ps2_clk = 1'b1, ps2_data = 1'b1;
    reg  [7:0] dip = 8'hA5;

    wire        s_clk, s_cke, s_cs_n, s_ras_n, s_cas_n, s_we_n, s_ldqm, s_udqm;
    wire [1:0]  s_ba;
    wire [12:0] s_a;
    wire [15:0] s_dq;

    probe dut (
        .clk_21m (clk), .fnr_n (fnr_n), .esp_txd (fpga_txd), .esp_rxd (host_txd),
        .led (led), .led9 (led9),
        .vga_r (vr), .vga_g (vg), .vga_b (vb), .vga_hs (vhs), .vga_vs (vvs),
        .sd_clk (sd_clk), .sd_mosi (sd_mosi), .sd_miso (sd_miso), .sd_cs_n (sd_cs_n),
        .ps2_clk (ps2_clk), .ps2_data (ps2_data), .dip (dip),
        .sdram_clk (s_clk), .sdram_cke (s_cke), .sdram_cs_n (s_cs_n), .sdram_ras_n (s_ras_n),
        .sdram_cas_n (s_cas_n), .sdram_we_n (s_we_n), .sdram_ba (s_ba), .sdram_a (s_a),
        .sdram_ldqm (s_ldqm), .sdram_udqm (s_udqm), .sdram_dq (s_dq)
    );
    defparam dut.mem.INIT_CYCLES = 200;
    defparam dut.br.TRIAL_LOG2   = 16;

    sdram_model ram (
        .clk (s_clk), .cke (s_cke), .cs_n (s_cs_n), .ras_n (s_ras_n), .cas_n (s_cas_n),
        .we_n (s_we_n), .ba (s_ba), .a (s_a), .dqm ({s_udqm, s_ldqm}), .dq (s_dq)
    );

    integer errors = 0;
    integer div = 373;

    task check(input cond, input [8*64-1:0] msg);
        if (!cond) begin
            $display("FAIL: %0s", msg);
            errors = errors + 1;
        end
    endtask

    function [15:0] crc_upd(input [15:0] c, input [7:0] d);
        integer k;
        begin
            crc_upd = c;
            for (k = 7; k >= 0; k = k - 1)
                crc_upd = {crc_upd[14:0], 1'b0} ^ ((crc_upd[15] ^ d[k]) ? 16'h1021 : 16'h0);
        end
    endfunction

    // ---------------------------------------------------------------- UART, host side
    task uart_send(input [7:0] v);
        integer j;
        begin
            host_txd = 1'b0;
            repeat (div) @(posedge clk);
            for (j = 0; j < 8; j = j + 1) begin
                host_txd = v[j];
                repeat (div) @(posedge clk);
            end
            host_txd = 1'b1;
            repeat (div) @(posedge clk);
        end
    endtask

    task slip_send(input [7:0] v);
        if (v == 8'hC0) begin uart_send(8'hDB); uart_send(8'hDC); end
        else if (v == 8'hDB) begin uart_send(8'hDB); uart_send(8'hDD); end
        else uart_send(v);
    endtask

    // Request: req[0..req_n-1] is chan, op, tag, args.
    reg [7:0] req [0:255];
    integer   req_n;

    task send_frame(input corrupt);
        integer k;
        reg [15:0] c;
        begin
            c = 16'hFFFF;
            uart_send(8'hC0);
            for (k = 0; k < req_n; k = k + 1) begin
                slip_send(req[k]);
                c = crc_upd(c, req[k]);
            end
            if (corrupt) c = c ^ 16'h0001;
            slip_send(c[15:8]);
            slip_send(c[7:0]);
            uart_send(8'hC0);
        end
    endtask

    // ---------------------------------------------------------------- UART, receive and deframe
    reg [7:0] rsp [0:1023];                 // last complete good frame, CRC stripped
    integer   rsp_n = 0;
    integer   frames = 0, bad_frames = 0;
    reg [7:0] cur [0:1023];
    integer   cur_n = 0;
    reg       esc = 0;
    reg [7:0] rb;
    integer   ri, k2;
    reg [15:0] rc;

    initial begin
        wait (dut.rst === 1'b0);
        forever begin
            @(negedge fpga_txd);
            repeat (div / 2) @(posedge clk);
            if (fpga_txd === 1'b0) begin
                for (ri = 0; ri < 8; ri = ri + 1) begin
                    repeat (div) @(posedge clk);
                    rb[ri] = fpga_txd;
                end
                repeat (div) @(posedge clk);
                if (fpga_txd !== 1'b1) begin
                    $display("FAIL: framing error from the DUT");
                    errors = errors + 1;
                end
                if (rb == 8'hC0) begin
                    if (cur_n > 0) begin
                        rc = 16'hFFFF;
                        for (k2 = 0; k2 < cur_n; k2 = k2 + 1) rc = crc_upd(rc, cur[k2]);
                        if (rc == 16'h0000 && cur_n >= 6) begin
                            for (k2 = 0; k2 < cur_n - 2; k2 = k2 + 1) rsp[k2] = cur[k2];
                            rsp_n  = cur_n - 2;
                            frames = frames + 1;
                        end else
                            bad_frames = bad_frames + 1;
                    end
                    cur_n = 0;
                    esc   = 0;
                end else if (rb == 8'hDB)
                    esc = 1;
                else begin
                    cur[cur_n] = esc ? ((rb == 8'hDC) ? 8'hC0 : (rb == 8'hDD) ? 8'hDB : rb) : rb;
                    cur_n = cur_n + 1;
                    esc   = 0;
                end
            end
        end
    end

    // Send req, wait for one response frame (or a timeout).
    task transact(input integer max_cycles, output ok);
        integer f0, t;
        begin
            f0 = frames;
            send_frame(1'b0);
            t = 0;
            while (frames == f0 && t < max_cycles) begin
                @(posedge clk);
                t = t + 1;
            end
            ok = (frames != f0);
            if (!ok) $display("  (no response)");
        end
    endtask

    task set_hdr(input [7:0] op, input [7:0] tag);
        begin
            req[0] = 8'd0; req[1] = op; req[2] = tag; req_n = 3;
        end
    endtask

    task put32(input [31:0] v);
        begin
            req[req_n] = v[31:24]; req[req_n+1] = v[23:16];
            req[req_n+2] = v[15:8]; req[req_n+3] = v[7:0];
            req_n = req_n + 4;
        end
    endtask

    task put16(input [15:0] v);
        begin
            req[req_n] = v[15:8]; req[req_n+1] = v[7:0];
            req_n = req_n + 2;
        end
    endtask

    task check_rsp_hdr(input [7:0] op, input [7:0] tag, input [7:0] status);
        begin
            check(rsp[0] == 8'd0 && rsp[1] == (op | 8'h80) && rsp[2] == tag,
                  "response header (chan/op/tag)");
            if (rsp[3] !== status) begin
                $display("FAIL: status %0d, expected %0d", rsp[3], status);
                errors = errors + 1;
            end
        end
    endtask

    // ---------------------------------------------------------------- tests
    reg ok;
    integer k, wbase;
    reg [7:0] wdata [0:31];
    localparam BYTE_CYC = 10 * 373;

    initial begin
        if ($test$plusargs("vcd")) begin
            $dumpfile("build/probe.vcd");
            $dumpvars(0, tb_probe);
        end
        #50  fnr_n = 1'b0;
        #500 fnr_n = 1'b1;
        wait (dut.mready === 1'b1);
        repeat (100) @(posedge clk);

        $display("1. PING");
        set_hdr(8'h00, 8'h11);
        transact(80 * BYTE_CYC, ok);
        check(ok, "ping answered");
        check_rsp_hdr(8'h00, 8'h11, 8'd0);
        check(rsp_n == 17, "ping body length");
        check(rsp[4] == "O" && rsp[5] == "C" && rsp[6] == "8" && rsp[7] == "6", "ping magic");
        check(rsp[16][0] == 1'b1, "ping: SDRAM ready flag");
        check({rsp[14], rsp[15]} == 16'd373, "ping: div");

        $display("2. WRITE 19 bytes at 0x2001, READ 23 bytes from 0x1fff");
        for (k = 0; k < 32; k = k + 1) wdata[k] = 8'h40 + k * 3;
        // background: known bytes around the target
        set_hdr(8'h02, 8'h21); put32(32'h00001FFC);
        for (k = 0; k < 30; k = k + 1) begin req[req_n] = 8'hEE; req_n = req_n + 1; end
        transact(200 * BYTE_CYC, ok);
        check(ok, "background write answered");
        check_rsp_hdr(8'h02, 8'h21, 8'd0);
        set_hdr(8'h02, 8'h22); put32(32'h00002001);
        for (k = 0; k < 19; k = k + 1) begin req[req_n] = wdata[k]; req_n = req_n + 1; end
        transact(200 * BYTE_CYC, ok);
        check(ok && rsp_n == 4, "write answered, no body");
        set_hdr(8'h01, 8'h23); put32(32'h00001FFF); put16(16'd23);
        transact(200 * BYTE_CYC, ok);
        check(ok, "read answered");
        check_rsp_hdr(8'h01, 8'h23, 8'd0);
        check(rsp_n == 4 + 23, "read body length");
        for (k = 0; k < 23; k = k + 1)
            if (rsp[4 + k] !== ((k >= 2 && k < 21) ? wdata[k - 2] : 8'hEE)) begin
                $display("FAIL: read byte %0d = %02h", k, rsp[4 + k]);
                errors = errors + 1;
            end

        $display("3. bytes that need SLIP escaping");
        set_hdr(8'h02, 8'hC0); put32(32'h00000100);
        req[req_n] = 8'hC0; req[req_n+1] = 8'hDB; req[req_n+2] = 8'hDC; req[req_n+3] = 8'hDD;
        req_n = req_n + 4;
        transact(200 * BYTE_CYC, ok);
        check(ok, "write (tag C0) answered");
        check_rsp_hdr(8'h02, 8'hC0, 8'd0);
        set_hdr(8'h01, 8'hDB); put32(32'h00000100); put16(16'd4);
        transact(200 * BYTE_CYC, ok);
        check(ok && rsp_n == 8 && rsp[4] == 8'hC0 && rsp[5] == 8'hDB && rsp[6] == 8'hDC &&
              rsp[7] == 8'hDD, "escaped bytes read back");

        $display("4. MEMTEST 3000 words from word 0x300 (crosses a row)");
        set_hdr(8'h03, 8'h44); put32(32'h00000300); put32(32'd3000); put16(16'h1234);
        transact(200 * BYTE_CYC + 3000 * 40, ok);
        check(ok, "memtest answered");
        check_rsp_hdr(8'h03, 8'h44, 8'd0);
        check(rsp_n == 16, "memtest body length");
        check({rsp[4], rsp[5], rsp[6], rsp[7]} == 32'd0, "memtest: zero errors");
        $display("  memtest errors=%0d", {rsp[4], rsp[5], rsp[6], rsp[7]});

        $display("5. bad CRC: no answer, LED4 on");
        set_hdr(8'h00, 8'h55);
        k = frames;
        send_frame(1'b1);
        repeat (60 * BYTE_CYC) @(posedge clk);
        check(frames == k, "no answer to a bad frame");
        check(led[3] == 1'b1, "bad-frame LED");

        $display("6. bad length, unknown opcode");
        set_hdr(8'h01, 8'h66); put32(32'h0);                        // READ without a length
        transact(80 * BYTE_CYC, ok);
        check(ok, "bad-length request answered");
        check_rsp_hdr(8'h01, 8'h66, 8'd2);
        set_hdr(8'h7E, 8'h67);
        transact(80 * BYTE_CYC, ok);
        check(ok, "bad-opcode request answered");
        check_rsp_hdr(8'h7E, 8'h67, 8'd1);

        $display("7. BAUD to div 43, committed by a PING at the new rate");
        set_hdr(8'h04, 8'h77); put16(16'd43);
        transact(80 * BYTE_CYC, ok);
        check(ok, "baud answered");
        check_rsp_hdr(8'h04, 8'h77, 8'd0);
        repeat (2 * BYTE_CYC) @(posedge clk);
        check(dut.div == 16'd43 && dut.trial == 1'b1, "switched to div 43, in trial");
        div = 43;
        set_hdr(8'h00, 8'h78);
        transact(80 * 10 * 43, ok);
        check(ok, "ping at the new rate answered");
        check({rsp[14], rsp[15]} == 16'd43, "ping reports div 43");
        check(dut.trial == 1'b0, "trial committed");

        $display("8. BAUD to div 21 that the host never follows: revert");
        set_hdr(8'h04, 8'h88); put16(16'd21);
        transact(80 * 10 * 43, ok);
        check(ok, "baud answered");
        repeat (4 * 10 * 43) @(posedge clk);
        check(dut.div == 16'd21, "switched to div 21");
        repeat ((1 << 16) + 1000) @(posedge clk);
        check(dut.div == 16'd43 && dut.trial == 1'b0, "reverted to div 43");
        set_hdr(8'h00, 8'h89);
        transact(80 * 10 * 43, ok);
        check(ok, "ping after revert answered");

        $display("9. VRAM and video registers");
        set_hdr(8'h01, 8'h90); put32(32'h01000000); put16(16'd4);          // test card, cell 0-1
        transact(80 * BYTE_CYC, ok);
        check(ok && rsp_n == 8, "VRAM read answered");
        check(rsp[4] == 8'h20 && rsp[5] == 8'h1F, "test card: cell 0 is a blue title-bar space");
        set_hdr(8'h02, 8'h91); put32(32'h01000000);
        req[req_n] = 8'h41; req[req_n+1] = 8'h1F; req_n = req_n + 2;     // 'A', white on blue
        transact(80 * BYTE_CYC, ok);
        check(ok, "VRAM write answered");
        set_hdr(8'h01, 8'h92); put32(32'h01000000); put16(16'd2);
        transact(80 * BYTE_CYC, ok);
        check(ok && rsp[4] == 8'h41 && rsp[5] == 8'h1F, "VRAM read back");
        set_hdr(8'h01, 8'h93); put32(32'h02000000); put16(16'd8);
        transact(80 * BYTE_CYC, ok);
        check(ok && rsp_n == 12, "video registers read");
        check(rsp[4] == 8'h00 && rsp[5] == 8'h00 && rsp[6] == 8'hFF && rsp[7] == 8'h07 &&
              rsp[8] == 8'd14 && rsp[9] == 8'd15 && rsp[10] == 8'h03, "video register defaults");
        set_hdr(8'h02, 8'h94); put32(32'h02000006); req[req_n] = 8'h02; req_n = req_n + 1;
        transact(80 * BYTE_CYC, ok);                                    // blink off, video on
        set_hdr(8'h01, 8'h95); put32(32'h02000006); put16(16'd1);
        transact(80 * BYTE_CYC, ok);
        check(ok && rsp[4] == 8'h02, "video control register write");

        $display("10. pixels of cell 0 ('A', white on blue)");
        pix_check = 1;
        wait (pix_done);
        check(pix_bad == 0 && pix_seen == 128, "cell 0 pixels match the font");
        $display("  checked %0d pixels, %0d wrong; hsync pulses per frame %0d", pix_seen, pix_bad,
                 hs_count);
        check(hs_count == 806, "806 lines per frame");

        $display("11. SPI");
        // a) 3 bytes out with CS asserted, then released; slave answers 11 22 33
        sl_out[0] = 8'h11; sl_out[1] = 8'h22; sl_out[2] = 8'h33; sl_n = 3; sl_i = 0; sl_got = 0;
        set_hdr(8'h05, 8'hA1);
        req[3] = 8'h01; req[4] = 8'hFF; req[5] = 8'd2; req[6] = 8'd0; req[7] = 8'd3;
        req[8] = 8'h40; req[9] = 8'h95; req[10] = 8'hC3; req_n = 11;
        transact(80 * BYTE_CYC, ok);
        check(ok && rsp_n == 7 && rsp[3] == 0, "SPI answered with 3 bytes");
        check(rsp[4] == 8'h11 && rsp[5] == 8'h22 && rsp[6] == 8'h33, "SPI bytes in");
        check(sl_got == 3 && sl_in[0] == 8'h40 && sl_in[1] == 8'h95 && sl_in[2] == 8'hC3,
              "SPI bytes out");
        check(sd_cs_n == 1'b1, "CS released after");
        // b) skip mode: FF FF FF then FE A5 5A; ask for 3 bytes after skipping FF, keep CS low
        sl_out[0] = 8'hFF; sl_out[1] = 8'hFF; sl_out[2] = 8'hFF; sl_out[3] = 8'hFE;
        sl_out[4] = 8'hA5; sl_out[5] = 8'h5A; sl_n = 6; sl_i = 0; sl_got = 0;
        set_hdr(8'h05, 8'hA2);
        req[3] = 8'h07; req[4] = 8'hFF; req[5] = 8'd2; req[6] = 8'd0; req[7] = 8'd3; req_n = 8;
        transact(80 * BYTE_CYC, ok);
        check(ok && rsp_n == 7 && rsp[3] == 0, "skip mode answered");
        check(rsp[4] == 8'hFE && rsp[5] == 8'hA5 && rsp[6] == 8'h5A, "skip mode bytes");
        check(sl_got == 6, "skip mode clocked 6 bytes");
        check(sd_cs_n == 1'b0, "CS kept asserted");
        // c) skip timeout: the slave only ever sends FF
        sl_n = 0; sl_i = 0;
        set_hdr(8'h05, 8'hA3);
        req[3] = 8'h04; req[4] = 8'hFF; req[5] = 8'd1; req[6] = 8'd0; req[7] = 8'd1; req_n = 8;
        transact(80 * BYTE_CYC + 65536 * 20, ok);
        check(ok && rsp_n == 4 && rsp[3] == 8'd5, "skip timeout status");
        check(sd_cs_n == 1'b1, "CS released after timeout");

        $display("12. keyboard FIFO, DIP, LEDs, POST");
        ps2_send(8'h1C); ps2_send(8'hF0); ps2_send(8'h1C);      // 'A' make, break
        set_hdr(8'h01, 8'hB1); put32(32'h03000000); put16(16'd6);
        transact(80 * BYTE_CYC, ok);
        check(ok && rsp_n == 10, "board registers read");
        check(rsp[6] == 8'hA5, "DIP switches");
        check(rsp[8] == 8'd3 && rsp[9] == 8'd0, "3 keyboard bytes waiting, none dropped");
        set_hdr(8'h01, 8'hB2); put32(32'h03000100); put16(16'd8);  // 4 pops
        transact(80 * BYTE_CYC, ok);
        check(ok && rsp_n == 12, "keyboard pops answered");
        check(rsp[4] == 8'h1C && rsp[5] == 8'd1 && rsp[6] == 8'hF0 && rsp[7] == 8'd1 &&
              rsp[8] == 8'h1C && rsp[9] == 8'd1 && rsp[11] == 8'd0, "keyboard bytes in order, then empty");
        check(dut.kb_n == 5'd0, "FIFO empty after pops");
        set_hdr(8'h02, 8'hB3); put32(32'h03000000); req[req_n] = 8'h3C; req[req_n+1] = 8'h02;
        req_n = req_n + 2;
        transact(80 * BYTE_CYC, ok);
        check(ok && led == 8'h3C, "LED mode 2 shows the host value");
        set_hdr(8'h02, 8'hB4); put32(32'h03000001); req[req_n] = 8'h01; req[req_n+1] = 8'h00;
        req[req_n+2] = 8'h99; req_n = req_n + 3;                    // mode 1, (DIP ignored), POST 99
        transact(80 * BYTE_CYC, ok);
        check(ok && led == 8'h99, "LED mode 1 shows the POST code");

        $display("SDRAM model: %0d reads, %0d writes, %0d refreshes, %0d violations",
                 ram.reads, ram.writes, ram.refreshes, ram.errors);
        check(ram.errors == 0, "SDRAM protocol/timing violations");
        check(ram.refreshes > 10, "refresh running");
        check(bad_frames == 0, "no corrupt frames from the DUT");

        if (errors == 0) $display("PASS");
        else $display("FAILED: %0d error(s)", errors);
        $finish;
    end

    // ---------------------------------------------------------------- PS/2 device (keyboard MCU)
    // 11-bit frames, ~12.5 kHz clock; data changes while the clock is high.
    task ps2_send(input [7:0] v);
        integer j;
        reg [10:0] f;
        begin
            f = {1'b1, ~^v, v, 1'b0};               // stop, odd parity, data LSB first, start
            for (j = 0; j < 11; j = j + 1) begin
                ps2_data = f[j];
                #20000 ps2_clk = 1'b0;
                #40000 ps2_clk = 1'b1;
                #20000;
            end
            #100000;
        end
    endtask

    // ---------------------------------------------------------------- scripted SPI slave (mode 0)
    // Sends sl_out[0..sl_n-1] (then FF), MSB first; MISO changes on falling SCLK. Records MOSI.
    reg [7:0] sl_out [0:15];
    reg [7:0] sl_in  [0:15];
    integer   sl_n = 0, sl_i = 0, sl_got = 0, sl_bit = 0;
    reg [7:0] sl_cur, sl_sh;
    always @(negedge sd_cs_n) begin
        sl_bit = 0;
        sl_cur = (sl_i < sl_n) ? sl_out[sl_i] : 8'hFF;
        sd_miso = sl_cur[7];
    end
    always @(posedge sd_clk) if (!sd_cs_n || 1) begin
        sl_sh = {sl_sh[6:0], sd_mosi};
        sl_bit = sl_bit + 1;
        if (sl_bit == 8) begin
            if (sl_got < 16) sl_in[sl_got] = sl_sh;
            sl_got = sl_got + 1;
            sl_i = sl_i + 1;
            sl_bit = 0;
        end
    end
    always @(negedge sd_clk) begin
        if (sl_bit == 0) sl_cur = (sl_i < sl_n) ? sl_out[sl_i] : 8'hFF;
        sd_miso = sl_cur[7 - sl_bit];
    end

    // ---------------------------------------------------------------- pixel checker
    // rgb registered at a pixel clock edge belongs to the timing coordinates 4 cycles earlier;
    // sampling at the next edge makes that 5 (h[4]).
    reg [7:0]  fontrom [0:4095];
    initial $readmemh("../rtl/video/font_cp437.hex", fontrom);
    reg [10:0] hx [0:4];
    reg [9:0]  hy [0:4];
    reg        pix_check = 0, pix_done = 0, armed = 0;
    integer    pix_seen = 0, pix_bad = 0, hs_count = 0, hs_run = 0, q;
    reg        vhs_d = 1, vvs_d = 1;
    reg        on;
    always @(posedge dut.pclk) begin
        for (q = 4; q > 0; q = q - 1) begin hx[q] = hx[q-1]; hy[q] = hy[q-1]; end
        hx[0] = dut.vid.t_x;
        hy[0] = dut.vid.t_y;
        if (vhs_d && !vhs) hs_run = hs_run + 1;
        if (vvs_d && !vvs) begin
            if (armed) hs_count = hs_run;
            hs_run = 0;
        end
        vhs_d = vhs; vvs_d = vvs;
        if (pix_check && !pix_done) begin
            if (hx[4] == 0 && hy[4] == 0) armed = 1;            // start from a fresh frame
            if (armed && hx[4] >= 192 && hx[4] < 200 && hy[4] >= 184 && hy[4] < 200) begin
                on = fontrom[{8'h41, hy[4][3:0] - 4'd8}][7 - (hx[4] - 192)];
                pix_seen = pix_seen + 1;
                if ({vr, vg, vb} !== (on ? {6'h3F, 6'h3F, 6'h3F} : {6'h00, 6'h00, 6'h2A})) begin
                    if (pix_bad < 5) $display("  pixel (%0d,%0d) = %h %h %h", hx[4], hy[4], vr, vg, vb);
                    pix_bad = pix_bad + 1;
                end
            end
            if (armed && hy[4] == 805 && hx[4] == 1343) pix_done = 1;
        end
    end

    initial begin
        #2_000_000_000;
        $display("FAIL: global timeout");
        $finish;
    end
endmodule
