// Whole-SoC simulation (rtl/soc.v) with the SDRAM model behind the real controller.
//
// Two modes:
//   default    link boot, as ocb.py boot: hold the CPU, (BIOS + link-disk ROM preloaded into
//              SDRAM), release it with the boot ROM overlay off, serve the link disk.
//   +sdboot    standalone: nothing preloaded, the CPU starts in the boot ROM by itself and boots
//              from the SD card model (+sd=path, default build/sdcard.img; tools/mksd.py). It plays the
// host's part the way host/ocb.py will on hardware, except that the BIOS, the option ROM and
// link-disk sectors go into the SDRAM model's array directly (through the link they'd cost
// seconds of simulated time). Through the real link (SLIP frames on the ESP UART pins):
//   - releasing the CPU (board register 8: run)
//   - completing each link-disk request (board register 10h: done)
//   - COM1 output, decoded from channel-1 frames
//
//   make -C sim vsoc XT_ARGS="+ms=30000"        (+type=..., +type_ms= as in tb_xt)
`timescale 1ns/1ps
module tb_soc;
    reg clk = 1'b0;
    always #11.64 clk = ~clk;                   // drives clk_21m; sys_pll_sim passes it through

    reg  fnr_n = 1'b1;
    reg  host_txd = 1'b1;
    wire fpga_txd;
    wire [7:0] led;
    wire led9, vhs, vvs, sd_clk, sd_mosi, sd_cs_n, sd_miso;
    wire [5:0] vr, vg, vb, dac_l, dac_r;
    reg  ps2_clk = 1'b1, ps2_data = 1'b1;

    wire        s_clk, s_cke, s_cs_n, s_ras_n, s_cas_n, s_we_n, s_ldqm, s_udqm;
    wire [1:0]  s_ba;
    wire [12:0] s_a;
    wire [15:0] s_dq;

    soc #(.SDRAM_INIT(200)) dut (
        .clk_21m (clk), .fnr_n (fnr_n), .esp_txd (fpga_txd), .esp_rxd (host_txd),
        .led (led), .led9 (led9), .vga_r (vr), .vga_g (vg), .vga_b (vb), .vga_hs (vhs),
        .vga_vs (vvs), .sd_clk (sd_clk), .sd_mosi (sd_mosi), .sd_miso (sd_miso), .sd_cs_n (sd_cs_n),
        .ps2_clk (ps2_clk), .ps2_data (ps2_data), .dip (dip_v), .dac_l (dac_l), .dac_r (dac_r),
        .sdram_clk (s_clk), .sdram_cke (s_cke), .sdram_cs_n (s_cs_n), .sdram_ras_n (s_ras_n),
        .sdram_cas_n (s_cas_n), .sdram_we_n (s_we_n), .sdram_ba (s_ba), .sdram_a (s_a),
        .sdram_ldqm (s_ldqm), .sdram_udqm (s_udqm), .sdram_dq (s_dq)
    );

    reg [7:0] dip_v;                        // +dip=hex (ON = 1); default: only SW3 (the board now)
    initial if (!$value$plusargs("dip=%h", dip_v)) dip_v = 8'h04;

    sdcard_model #(.SDHC(0)) card (.sclk (sd_clk), .cs_n (sd_cs_n), .mosi (sd_mosi), .miso (sd_miso));
    reg [8*256-1:0] sd_path;
    integer sdfd, sd_bytes = 0;
    reg sdboot;
    initial begin
        sdboot = $test$plusargs("sdboot");
        if (!$value$plusargs("sd=%s", sd_path)) sd_path = "build/sdcard.img";
        sdfd = $fopen(sd_path, "rb");
        if (sdfd != 0) begin sd_bytes = $fread(card.mem, sdfd); $fclose(sdfd); end
        $display("SD card: %0d bytes from %0s%0s", sd_bytes, sd_path, sdboot ? " (standalone SD boot)" : "");
    end

    sdram_model ram (
        .clk (s_clk), .cke (s_cke), .cs_n (s_cs_n), .ras_n (s_ras_n), .cas_n (s_cas_n),
        .we_n (s_we_n), .ba (s_ba), .a (s_a), .dqm ({s_udqm, s_ldqm}), .dq (s_dq)
    );

    integer cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;
    function integer now_ms;
        input dummy;
        now_ms = cyc / 42955;
    endfunction

    // ---------------------------------------------------------------- SDRAM backdoor
    // CPU physical byte address -> model word index: word = a >> 1, bank = word[10:9],
    // row = word[23:11], col = word[8:0]; the model keeps {bank, row[7:0], col}.
    function [18:0] widx(input [19:0] a);
        reg [18:0] w;
        begin
            w = a[19:1];
            widx = {w[10:9], w[18:11], w[8:0]};
        end
    endfunction
    task poke(input [19:0] a, input [7:0] v);
        begin
            if (a[0]) ram.mem[widx(a)][15:8] = v;
            else      ram.mem[widx(a)][7:0]  = v;
        end
    endtask
    function [7:0] peek(input [19:0] a);
        peek = a[0] ? ram.mem[widx(a)][15:8] : ram.mem[widx(a)][7:0];
    endfunction

    reg [7:0] bios [0:16383];
    reg [7:0] rom  [0:2047];
    integer i;
    initial begin
        for (i = 0; i < (1 << 19); i = i + 1) ram.mem[i] = 16'h0000;
        $readmemh("build/bios.hex", bios);
        $readmemh("build/linkdisk.hex", rom);
        if (!$test$plusargs("sdboot")) begin
            for (i = 0; i < 16384; i = i + 1) poke(20'hFC000 + i, bios[i]);
            for (i = 0; i < 2048; i = i + 1)  poke(20'hC8000 + i, rom[i]);
        end
        // +comtest: instead of the BIOS, a program that writes "COM1 OK" to 3F8h and halts
        if ($test$plusargs("comtest")) begin
                poke(20'h00500 + 0, 8'hBA);
                poke(20'h00500 + 1, 8'hF8);
                poke(20'h00500 + 2, 8'h03);
                poke(20'h00500 + 3, 8'hB0);
                poke(20'h00500 + 4, 8'h43);
                poke(20'h00500 + 5, 8'hEE);
                poke(20'h00500 + 6, 8'hB0);
                poke(20'h00500 + 7, 8'h4F);
                poke(20'h00500 + 8, 8'hEE);
                poke(20'h00500 + 9, 8'hB0);
                poke(20'h00500 + 10, 8'h4D);
                poke(20'h00500 + 11, 8'hEE);
                poke(20'h00500 + 12, 8'hB0);
                poke(20'h00500 + 13, 8'h31);
                poke(20'h00500 + 14, 8'hEE);
                poke(20'h00500 + 15, 8'hB0);
                poke(20'h00500 + 16, 8'h20);
                poke(20'h00500 + 17, 8'hEE);
                poke(20'h00500 + 18, 8'hB0);
                poke(20'h00500 + 19, 8'h4F);
                poke(20'h00500 + 20, 8'hEE);
                poke(20'h00500 + 21, 8'hB0);
                poke(20'h00500 + 22, 8'h4B);
                poke(20'h00500 + 23, 8'hEE);
                poke(20'h00500 + 24, 8'hB0);
                poke(20'h00500 + 25, 8'h0D);
                poke(20'h00500 + 26, 8'hEE);
                poke(20'h00500 + 27, 8'hB0);
                poke(20'h00500 + 28, 8'h0A);
                poke(20'h00500 + 29, 8'hEE);
                poke(20'h00500 + 30, 8'hF4);
                poke(20'h00500 + 31, 8'hEB);
                poke(20'h00500 + 32, 8'hFD);
                poke(20'hFFFF0, 8'hEA); poke(20'hFFFF1, 8'h00); poke(20'hFFFF2, 8'h05);
                poke(20'hFFFF3, 8'h00); poke(20'hFFFF4, 8'h00);
        end
    end

    // ---------------------------------------------------------------- link: host side
    integer div = 21;                   // the link at power-up (soc LINK_DIV)
    localparam BYTE_CYC = 10 * 373;

    function [15:0] crc_upd(input [15:0] c, input [7:0] d);
        integer k;
        begin
            crc_upd = c;
            for (k = 7; k >= 0; k = k - 1)
                crc_upd = {crc_upd[14:0], 1'b0} ^ ((crc_upd[15] ^ d[k]) ? 16'h1021 : 16'h0);
        end
    endfunction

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

    reg [7:0] req [0:63];
    integer   req_n;
    reg [7:0] tag = 0;
    reg       link_lock = 0;                // one sender at a time

    task send_frame;
        integer k;
        reg [15:0] c;
        begin
            while (link_lock) @(posedge clk);
            link_lock = 1;
            c = 16'hFFFF;
            uart_send(8'hC0);
            for (k = 0; k < req_n; k = k + 1) begin
                slip_send(req[k]);
                c = crc_upd(c, req[k]);
            end
            slip_send(c[15:8]);
            slip_send(c[7:0]);
            uart_send(8'hC0);
            link_lock = 0;
        end
    endtask

    task board_write(input [7:0] off, input [7:0] v);
        begin
            tag = tag + 1;
            req[0] = 8'h00; req[1] = 8'h02; req[2] = tag;
            req[3] = 8'h03; req[4] = 8'h00; req[5] = 8'h00; req[6] = off; req[7] = v;
            req_n = 8;
            send_frame;
        end
    endtask

    // receiver: decode frames, print COM1 (channel 1) bytes
    reg [7:0] cur [0:1023];
    integer   cur_n = 0, ri, k2, com_bytes = 0, frames = 0;
    reg       esc = 0;
    reg [7:0] rb;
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
                if (rb == 8'hC0) begin
                    if (cur_n >= 3) begin
                        rc = 16'hFFFF;
                        for (k2 = 0; k2 < cur_n; k2 = k2 + 1) rc = crc_upd(rc, cur[k2]);
                        if (rc == 16'h0000) begin
                            frames = frames + 1;
                            if (cur[0] == 8'h01)
                                for (k2 = 1; k2 < cur_n - 2; k2 = k2 + 1) begin
                                    $write("%c", cur[k2]);
                                    com_bytes = com_bytes + 1;
                                end
                        end else
                            $display("[%0d ms] bad frame from the FPGA", now_ms(0));
                    end
                    cur_n = 0; esc = 0;
                end else if (rb == 8'hDB)
                    esc = 1;
                else begin
                    cur[cur_n] = esc ? ((rb == 8'hDC) ? 8'hC0 : (rb == 8'hDD) ? 8'hDB : rb) : rb;
                    if (cur_n < 1023) cur_n = cur_n + 1;
                    esc = 0;
                end
            end
        end
    end

    // ---------------------------------------------------------------- link disk service
    localparam DISK_MAX = 64 * 1024 * 1024;
    reg [7:0] disk [0:DISK_MAX-1];
    integer   disk_bytes = 0, dfd, di, dn, reqs = 0;
    reg [8*256-1:0] disk_path;
    initial begin
        if (!$value$plusargs("disk=%s", disk_path)) disk_path = "build/disk.img";
        dfd = $fopen(disk_path, "rb");
        if (dfd != 0) begin disk_bytes = $fread(disk, dfd); $fclose(dfd); end
        $display("link disk: %0d bytes from %0s", disk_bytes, disk_path);
    end
    initial begin
        forever begin
            @(posedge clk);
            if (dut.ld_req === 1'b1) begin
                dn = dut.ld_count * 512;
                if (dut.ld_lba * 512 + dn <= disk_bytes)
                    for (di = 0; di < dn; di = di + 1)
                        if (dut.ld_cmd == 8'h02)
                            poke((dut.ld_addr + di) & 20'hFFFFF, disk[dut.ld_lba * 512 + di]);
                        else
                            disk[dut.ld_lba * 512 + di] = peek((dut.ld_addr + di) & 20'hFFFFF);
                reqs = reqs + 1;
                if (reqs <= 3 || reqs % 100 == 0)
                    $display("[%0d ms] disk request %0d: %s lba %0d x%0d", now_ms(0), reqs,
                             dut.ld_cmd == 8'h02 ? "read" : "write", dut.ld_lba, dut.ld_count);
                board_write(8'h10, (dut.ld_lba * 512 + dn <= disk_bytes) ? 8'h01 : 8'h03);
                while (dut.ld_req === 1'b1) @(posedge clk);
            end
        end
    end

    // ---------------------------------------------------------------- screen and POST
    // +vidcheck: every displayed cell the renderer reads from the line buffer must match SDRAM
    // (a row can lag by up to one row time when the CPU writes it after it was fetched)
    // In graphics the word is the one holding the pixel's byte: bank (line & 1), offset
    // (start + (line >> 1) * 40 + col / 2) mod 1000h words.
    integer vchk = 0, vbad = 0, gvchk = 0;
    reg     vchk_on, p_in = 1'b0, p_gfx = 1'b0, q_gfx = 1'b0;
    reg [13:0] p_cell;
    reg [7:0]  q_gl, p_gl;
    reg [6:0]  q_col, p_col;
    reg [19:0] g_a;
    initial vchk_on = $test$plusargs("vidcheck");
    always @(posedge dut.pclk) if (vchk_on) begin
        if (p_in && p_gfx) begin
            gvchk = gvchk + 1;
            g_a = 20'hB8000 + (p_gl[0] ? 20'h2000 : 20'h0) +
                  (((dut.vid.s_start + (p_gl >> 1) * 40 + (p_col >> 1)) & 12'hFFF) * 2);
            if (dut.vid.lb_q !== {peek(g_a + 1), peek(g_a)}) begin
                vbad = vbad + 1;
                if (vbad <= 5)
                    $display("[%0d ms] vidcheck: line %0d byte %0d shows %04h, SDRAM %05h has %02h%02h",
                             now_ms(0), p_gl, p_col, dut.vid.lb_q, g_a, peek(g_a + 1), peek(g_a));
            end
        end else if (p_in) begin
            vchk = vchk + 1;
            if (dut.vid.lb_q !== {peek(20'hB8000 + ((p_cell * 2 + 1) & 16'h7FFF)),
                                  peek(20'hB8000 + ((p_cell * 2) & 16'h7FFF))}) begin
                vbad = vbad + 1;
                if (vbad <= 5)
                    $display("[%0d ms] vidcheck: cell %0d shows %04h, SDRAM has %02h%02h", now_ms(0),
                             p_cell, dut.vid.lb_q, peek(20'hB8000 + ((p_cell * 2 + 1) & 16'h7FFF)),
                             peek(20'hB8000 + ((p_cell * 2) & 16'h7FFF)));
            end
        end
        p_in   <= dut.vid.a_in;
        p_cell <= dut.vid.a_cell;
        q_gl   <= dut.vid.gline;  p_gl  <= q_gl;    // (gline/col: the values a_* are taken from)
        q_col  <= dut.vid.col;    p_col <= q_col;
        q_gfx  <= dut.vid.s_gfx;  p_gfx <= q_gfx;
    end

    // +frame=path: at the end, write the last whole frame on the LCD as a PPM (1024x768, ASCII).
    // The colour outputs trail timing's t_x/t_y by four pixel clocks (stages A-D).
    reg [8*256-1:0] frame_path;
    reg     frame_on;
    reg [17:0] fb [0:1024*768-1];
    reg [10:0] fx [0:3];
    reg [9:0]  fy [0:3];
    integer fi;
    initial frame_on = $value$plusargs("frame=%s", frame_path);
    always @(posedge dut.pclk) if (frame_on) begin
        for (fi = 3; fi > 0; fi = fi - 1) begin fx[fi] <= fx[fi - 1]; fy[fi] <= fy[fi - 1]; end
        fx[0] <= dut.vid.t_x; fy[0] <= dut.vid.t_y;
        if (fx[3] < 11'd1024 && fy[3] < 10'd768)
            fb[fy[3] * 1024 + fx[3]] <= {dut.vga_r, dut.vga_g, dut.vga_b};
    end
    task dump_frame;
        integer fd, k;
        begin
            fd = $fopen(frame_path, "wb");
            $fwrite(fd, "P3\n1024 768\n63\n");
            for (k = 0; k < 1024 * 768; k = k + 1)
                $fwrite(fd, "%0d %0d %0d\n", fb[k][17:12], fb[k][11:6], fb[k][5:0]);
            $fclose(fd);
            $display("frame written to %0s", frame_path);
        end
    endtask

    // ...and in the stretched layout, the cell and font position of every pixel against
    // (x - 32) / 12 and (y - 9) / 30, computed here independently
    integer gchk = 0, gbad = 0, gx, gy;
    always @(posedge dut.pclk) if (vchk_on && dut.vid.s_str && dut.vid.in_area) begin
        gx = dut.vid.t_x - 32; gy = dut.vid.t_y - 9;
        gchk = gchk + 1;
        if (dut.vid.col != gx / 12 || dut.vid.row != gy / 30 ||
            dut.vid.xb != (gx % 12) * 2 / 3 || dut.vid.yl != (gy % 30) * 8 / 15) begin
            gbad = gbad + 1;
            if (gbad <= 5)
                $display("geocheck: x %0d y %0d -> col %0d row %0d xb %0d yl %0d", dut.vid.t_x,
                         dut.vid.t_y, dut.vid.col, dut.vid.row, dut.vid.xb, dut.vid.yl);
        end
    end

    // +busstat: how much of the CPU's running time goes to waiting on the memory/I/O bus
    integer bs_run = 0, bs_wait = 0, bs_cyc = 0, bs_mem = 0, bs_memwait = 0;
    reg     bs_on;
    initial bs_on = $test$plusargs("busstat");
    always @(posedge clk) if (bs_on && dut.cpu_run && !dut.cpu_rst) begin
        bs_run = bs_run + 1;
        if (dut.pc.bus_req) begin
            bs_wait = bs_wait + 1;
            if (!dut.pc.bus_io && !dut.pc.bus_inta) bs_memwait = bs_memwait + 1;
        end
        if (dut.pc.bus_ack) begin
            bs_cyc = bs_cyc + 1;
            if (!dut.pc.bus_io && !dut.pc.bus_inta) bs_mem = bs_mem + 1;
        end
    end

    task dump_screen;
        integer r, c, cidx, cols, rows;
        reg [7:0] ch;
        begin
            cols = dut.vid_wide ? 128 : 80; rows = dut.vid_wide ? 48 : 25;
            $display("---- screen (%0dx%0d) ----", cols, rows);
            for (r = 0; r < rows; r = r + 1) begin
                for (c = 0; c < cols; c = c + 1) begin
                    cidx = (dut.vid_start + r * cols + c) & 14'h3FFF;
                    ch = peek(20'hB8000 + cidx * 2);
                    $write("%c", (ch >= 8'h20 && ch < 8'h7F) ? ch : 8'h2E);
                end
                $write("|\n");
            end
        end
    endtask

    // +memtrace=N: print the CPU's first N memory transactions below 100h (low RAM test)
    integer memtrace, mt_n;
    initial begin
        mt_n = 0;
        if (!$value$plusargs("memtrace=%d", memtrace)) memtrace = 0;
    end
    integer memword;
    initial if (!$value$plusargs("memword=%h", memword)) memword = -1;
    always @(posedge clk)
        if (memword >= 0 && dut.c_mack && dut.c_mspace == 8'd0 && dut.c_maddr == memword)
            $display("[%0d ms] cpu %s word %06h be %b wdata %04h rdata %04h (model %04h)", now_ms(0),
                     dut.c_mwe ? "W" : "R", dut.c_maddr, dut.c_mbe, dut.c_mwdata, dut.mrdata,
                     ram.mem[widx({dut.c_maddr[18:0], 1'b0})]);
    always @(posedge clk)
        if (mt_n < memtrace && dut.c_mack && dut.c_mspace == 8'd0 && dut.c_maddr < 24'h80) begin
            mt_n = mt_n + 1;
            $display("cpu %s word %06h be %b wdata %04h rdata %04h", dut.c_mwe ? "W" : "R",
                     dut.c_maddr, dut.c_mbe, dut.c_mwdata, dut.mrdata);
        end

    reg [7:0] post_d = 8'h00;
    always @(posedge clk)
        if (dut.post != post_d) begin
            if (dut.post < 8'h80) $display("[%0d ms] POST %02h", now_ms(0), dut.post);
            post_d <= dut.post;
        end

    // ---------------------------------------------------------------- keyboard (PS/2, set 2)
    // +type=<text> at +type_ms ("~" = Enter), sent as the keyboard MCU would: make code, then
    // F0 + code, through ps2_rx and the set 2 -> 1 translator.
    function [7:0] set2;
        input [7:0] c;
        case (c)
            "a": set2 = 8'h1C; "b": set2 = 8'h32; "c": set2 = 8'h21; "d": set2 = 8'h23;
            "e": set2 = 8'h24; "f": set2 = 8'h2B; "g": set2 = 8'h34; "h": set2 = 8'h33;
            "i": set2 = 8'h43; "j": set2 = 8'h3B; "k": set2 = 8'h42; "l": set2 = 8'h4B;
            "m": set2 = 8'h3A; "n": set2 = 8'h31; "o": set2 = 8'h44; "p": set2 = 8'h4D;
            "q": set2 = 8'h15; "r": set2 = 8'h2D; "s": set2 = 8'h1B; "t": set2 = 8'h2C;
            "u": set2 = 8'h3C; "v": set2 = 8'h2A; "w": set2 = 8'h1D; "x": set2 = 8'h22;
            "y": set2 = 8'h35; "z": set2 = 8'h1A; "0": set2 = 8'h45; "1": set2 = 8'h16;
            "2": set2 = 8'h1E; "3": set2 = 8'h26; "4": set2 = 8'h25; "5": set2 = 8'h2E;
            "6": set2 = 8'h36; "7": set2 = 8'h3D; "8": set2 = 8'h3E; "9": set2 = 8'h46;
            " ": set2 = 8'h29; "-": set2 = 8'h4E; ".": set2 = 8'h49; "/": set2 = 8'h4A;
            "~": set2 = 8'h5A;
            default: set2 = 8'h29;
        endcase
    endfunction

    task ps2_send(input [7:0] v);
        integer j;
        reg [10:0] f;
        begin
            f = {1'b1, ~^v, v, 1'b0};
            for (j = 0; j < 11; j = j + 1) begin
                ps2_data = f[j];
                #20000 ps2_clk = 1'b0;
                #40000 ps2_clk = 1'b1;
                #20000;
            end
            #200000;
        end
    endtask

    reg [8*256-1:0] type_str;
    integer type_ms, tlen, ti;
    reg [7:0] tch;
    initial begin
        if ($value$plusargs("type=%s", type_str)) begin
            if (!$value$plusargs("type_ms=%d", type_ms)) type_ms = 30000;
            tlen = 0;
            while (tlen < 256 && type_str[8*tlen +: 8] != 8'h00) tlen = tlen + 1;
            wait (cyc >= type_ms * 42955);
            $display("[%0d ms] typing %0d characters (PS/2 set 2)", now_ms(0), tlen);
            for (ti = tlen - 1; ti >= 0; ti = ti - 1) begin
                tch = type_str[8*ti +: 8];
                ps2_send(set2(tch));
                #15000000;
                ps2_send(8'hF0);
                ps2_send(set2(tch));
                #15000000;
            end
        end
    end

    // ---------------------------------------------------------------- execution history
    // A ring of the last 64 events: instruction dispatches (CS:IP of the opcode, the opcode) and
    // interrupt acknowledges (vector). Printed once when the CPU first runs from RAM below
    // 1000h:0 during POST (the BIOS never does), or at the end.
`ifndef CPU_NEXT186                     // (MCL86's internals)
    wire        tr_disp = !dut.cpu_rst && !dut.pc.cpu.eu.eu_stall_pipeline &&
                          dut.pc.cpu.eu.eu_opcode_type == 3'h1 && dut.pc.cpu.eu.eu_jump_boolean &&
                          dut.pc.cpu.eu.eu_opcode_jump_src == 3'h1;
    reg  [47:0] ring [0:63];                // {type, cs, ip, byte}
    wire [19:0] phys = {dut.pc.cpu.biu.biu_register_cs, 4'h0} + {4'h0, dut.pc.cpu.biu.pfq_addr_out};
    integer     rp = 0, rk, dumped = 0;
    task dump_ring;
        integer q;
        reg [47:0] e;
        begin
            $display("---- last %0d events (oldest first) ----", rp < 64 ? rp : 64);
            for (q = (rp < 64 ? 0 : rp - 64); q < rp; q = q + 1) begin
                e = ring[q % 64];
                if (e[47:40] == 8'd1)
                    $display("  %04h:%04h  op %02h", e[39:24], e[23:8], e[7:0]);
                else
                    $display("  INTA vector %02h  (CS:IP %04h:%04h)", e[7:0], e[39:24], e[23:8]);
            end
        end
    endtask
    always @(posedge clk) begin
        if (tr_disp) begin
            ring[rp % 64] = {8'd1, dut.pc.cpu.biu.biu_register_cs, dut.pc.cpu.biu.pfq_addr_out,
                             dut.pc.cpu.eu.PFQ_TOP_BYTE};
            rp = rp + 1;
            if (!dumped && dut.post < 8'h20 && dut.post > 8'h01 &&
                !(phys >= 20'hFC000) && !(phys >= 20'hC8000 && phys < 20'hC8800)) begin
                dumped = 1;
                $display("[%0d ms] CPU left the ROM at POST %02h", now_ms(0), dut.post);
                dump_ring;
            end
        end
        if (dut.pc.bus_inta && dut.pc.ack_r && dut.pc.bus_second) begin
            ring[rp % 64] = {8'd2, dut.pc.cpu.biu.biu_register_cs, dut.pc.cpu.biu.pfq_addr_out,
                             dut.pc.bus_rdata};
            rp = rp + 1;
        end
    end
`else
    task dump_ring; begin end endtask
    integer dumped = 0;
`endif

    // ---------------------------------------------------------------- host polling traffic
    // +poll: keep reading the link-disk registers like ocb.py boot does, so the bridge competes
    // with the CPU for the memory arbiter all the time.
    integer polls = 0;
    initial begin
        if ($test$plusargs("poll")) begin
            wait (dut.cpu_run === 1'b1);
            forever begin
                tag = tag + 1;
                req[0] = 8'h00; req[1] = 8'h01; req[2] = tag;
                req[3] = 8'h03; req[4] = 8'h00; req[5] = 8'h00; req[6] = 8'h10;
                req[7] = 8'h00; req[8] = 8'h0C; req_n = 9;
                send_frame;
                polls = polls + 1;
                repeat (40 * BYTE_CYC) @(posedge clk);  // wait for the 12-byte answer
            end
        end
    end

    // ---------------------------------------------------------------- run
    integer ms;
    initial begin
        if (!$value$plusargs("ms=%d", ms)) ms = 15000;
        #50 fnr_n = 1'b0;
        #500 fnr_n = 1'b1;
        wait (dut.mready === 1'b1);
        repeat (100) @(posedge clk);
        if (sdboot)
            $display("[%0d ms] SDRAM ready; the CPU starts in the boot ROM", now_ms(0));
        else begin
            $display("[%0d ms] SDRAM ready; holding the CPU, then releasing it over the link", now_ms(0));
            board_write(8'h08, 8'h02);          // hold (turbo, overlay off)
            repeat (20000) @(posedge clk);      // board_write doesn't wait for the reply: a
            board_write(8'h08, 8'h03);          // frame arriving while the bridge is busy is lost
            $display("[%0d ms] CPU running from the BIOS", now_ms(0));
        end
        wait (cyc >= ms * 42955);
        $display("[%0d ms] end; POST %02h, CS:IP %04h:%04h, %0d disk requests, %0d COM1 bytes, %0d polls, SD %0d reads %0d writes (%0d/%0d multi), SDRAM violations %0d",
                 now_ms(0), dut.post, dut.cpu_cs, dut.cpu_ip,
                 reqs, com_bytes, polls, card.reads, card.writes, card.mreads, card.mwrites, ram.errors);
        dump_screen;
        if (bs_on) $display("busstat: %0d clocks running, %0d (%0d%%) with a bus cycle pending; %0d bus cycles (%0d memory), memory: %0d.%01d clocks each",
                            bs_run, bs_wait, $rtoi(100.0 * bs_wait / bs_run), bs_cyc, bs_mem, bs_memwait / bs_mem, (bs_memwait * 10 / bs_mem) % 10);
        if (bs_on) $display("cache: %0d hits, %0d misses (%0d%% hits)", dut.cache_hits, dut.cache_misses,
                            $rtoi(100.0 * dut.cache_hits / (dut.cache_hits + dut.cache_misses + 1)));
        if (vchk_on) $display("vidcheck: %0d text + %0d graphics pixels checked, %0d mismatches; geocheck (stretched): %0d pixels, %0d wrong",
                              vchk, gvchk, vbad, gchk, gbad);
        if (frame_on) dump_frame;
        if ($test$plusargs("history")) dump_ring;
        $finish;
    end
endmodule
