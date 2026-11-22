// System simulation: xt_core (CPU + chipset) with behavioral memory, running the real BIOS.
//
// Memory: 1 MB at the CPU's addresses (the SDRAM space; its write protection is xt_core's job)
// and the 4 KB text VRAM, both answering in 1-3 clocks. fw/build/bios.bin is loaded at FC000,
// fw/build/linkdisk.bin (the INT 13h option ROM) at C8000. The link-disk mailbox is served
// from a disk image (+disk=path, default build/disk.img), instantly.
// The testbench prints POST codes as they change and COM1 output, and dumps the text screen
// whenever the POST code changes and at the end.
//
//   make -C sim xt [XT_ARGS="+ms=2000"]    simulated milliseconds (default 1500)
`timescale 1ns/1ps
module tb_xt;
    reg clk = 0;
    always #11.64 clk = ~clk;                   // 42.95 MHz
    reg rst = 1;

    // 1.193182 MHz PIT tick: 42.95 / 36
    reg [5:0] tdiv = 0;
    reg       tick = 0;
    always @(posedge clk) begin
        tick <= (tdiv == 6'd35);
        tdiv <= (tdiv == 6'd35) ? 6'd0 : tdiv + 6'd1;
    end

    wire        m_req, m_we;
    wire [7:0]  m_space;
    wire [23:0] m_addr;
    wire [15:0] m_wdata;
    wire [1:0]  m_be;
    reg         m_ack = 0;
    reg  [15:0] m_rdata = 0;

    wire        com_tx_valid;
    wire [7:0]  com_tx_data, post;
    wire [10:0] crt_start, crt_cursor;
    wire [5:0]  crt_cs;
    wire [3:0]  crt_ce;
    wire [1:0]  crt_ctl;
    wire        kb_ready, spk;
    reg         kb_valid = 0;
    reg  [7:0]  kb_code = 0;
    wire        ld_req;
    wire [7:0]  ld_cmd, ld_count;
    wire [31:0] ld_lba;
    wire [19:0] ld_addr;
    reg         ld_done = 0, ld_err = 0;

    // a crude blanking signal for 3DAh: vertical blank 10% of a 60 Hz frame
    integer vcount = 0;
    reg     vblank = 0;
    always @(posedge clk) begin
        vcount <= (vcount == 715909) ? 0 : vcount + 1;
        vblank <= (vcount > 644318);
    end

    xt_core dut (
        .clk (clk), .rst (rst), .tick_pit (tick), .turbo (1'b1), .cc_div (8'd6), .boot_overlay (1'b0), .dev_wait (1'b0),
        .m_req (m_req), .m_we (m_we), .m_space (m_space), .m_addr (m_addr), .m_wdata (m_wdata),
        .m_be (m_be), .m_ack (m_ack), .m_rdata (m_rdata),
        .kb_valid (kb_valid), .kb_code (kb_code), .kb_ready (kb_ready), .spk (spk),
        .com_tx_valid (com_tx_valid), .com_tx_data (com_tx_data), .com_tx_ready (1'b1),
        .com_rx_valid (1'b0), .com_rx_data (8'h00), .com_rx_ready (),
        .crt_start (crt_start), .crt_cursor (crt_cursor), .crt_cur_start (crt_cs),
        .crt_cur_end (crt_ce), .crt_ctl (crt_ctl), .vid_vblank (vblank),
        .vid_blank (vblank || vcount[4]),
        .ld_req (ld_req), .ld_cmd (ld_cmd), .ld_lba (ld_lba), .ld_count (ld_count),
        .ld_addr (ld_addr), .ld_done (ld_done), .ld_err (ld_err),
        .dev_cs (), .dev_a (), .dev_wr (), .dev_rd (), .dev_din (), .dev_dout (8'hFF),
        .irq_ext (6'd0), .post (post), .cpu_halted_dbg (), .dbg_cs (), .dbg_ip ()
    );

    // ---------------------------------------------------------------- memory
    reg [7:0] ram  [0:(1<<20)-1];
    reg [7:0] vram [0:4095];
    integer i, wn = 0;
    initial begin
        for (i = 0; i < (1<<20); i = i + 1) ram[i] = 8'h00;
        for (i = 0; i < 4096; i = i + 2) begin vram[i] = 8'h20; vram[i+1] = 8'h07; end
        $readmemh("build/bios.hex", ram, 20'hFC000);
        $readmemh("build/linkdisk.hex", ram, 20'hC8000);
    end

    // ---------------------------------------------------------------- link disk
    localparam DISK_MAX = 64 * 1024 * 1024;
    reg [7:0] disk [0:DISK_MAX-1];
    integer   disk_bytes = 0, dfd, di, dn, reqs = 0;
    reg [8*256-1:0] disk_path;
    initial begin
        if (!$value$plusargs("disk=%s", disk_path)) disk_path = "build/disk.img";
        dfd = $fopen(disk_path, "rb");
        if (dfd != 0) begin
            disk_bytes = $fread(disk, dfd);
            $fclose(dfd);
        end
        $display("link disk: %0d bytes (%0d sectors) from %0s", disk_bytes, disk_bytes / 512, disk_path);
    end
    always @(posedge clk) begin
        ld_done <= 1'b0;
        if (ld_req && !ld_done) begin
            dn = ld_count * 512;
            ld_err <= (ld_lba * 512 + dn > disk_bytes);
            if (ld_lba * 512 + dn <= disk_bytes) begin
                for (di = 0; di < dn; di = di + 1)
                    if (ld_cmd == 8'h02) ram[(ld_addr + di) & 20'hFFFFF] = disk[ld_lba * 512 + di];
                    else                 disk[ld_lba * 512 + di] = ram[(ld_addr + di) & 20'hFFFFF];
            end
            reqs = reqs + 1;
            if (reqs <= 40 || now_ms(0) > 12000 || (reqs % 200) == 0)
                $display("[%0d ms] disk %s lba %0d x%0d -> %05h%s", now_ms(0),
                         ld_cmd == 8'h02 ? "read " : "write", ld_lba, ld_count, ld_addr,
                         (ld_lba * 512 + dn > disk_bytes) ? " (past the end)" : "");
            ld_done <= 1'b1;
        end
    end
    always @(posedge clk) begin
        m_ack <= 1'b0;
        if (m_req && !m_ack) begin
            if (wn == 0) begin
                m_ack <= 1'b1;
                if (m_space == 8'd1) begin
                    if (m_we) begin
                        if (m_be[0]) vram[{m_addr[10:0], 1'b0}] <= m_wdata[7:0];
                        if (m_be[1]) vram[{m_addr[10:0], 1'b1}] <= m_wdata[15:8];
                    end
                    m_rdata <= {vram[{m_addr[10:0], 1'b1}], vram[{m_addr[10:0], 1'b0}]};
                end else begin
                    if (m_we) begin
                        if (m_be[0]) ram[{m_addr[18:0], 1'b0}] <= m_wdata[7:0];
                        if (m_be[1]) ram[{m_addr[18:0], 1'b1}] <= m_wdata[15:8];
                    end
                    m_rdata <= {ram[{m_addr[18:0], 1'b1}], ram[{m_addr[18:0], 1'b0}]};
                end
                wn = $random & 1;
            end else
                wn = wn - 1;
        end
    end

    // ---------------------------------------------------------------- observers
    task dump_screen;
        integer r, c;
        reg [7:0] ch;
        begin
            $display("---- screen (start %0d, cursor %0d) ----", crt_start, crt_cursor);
            for (r = 0; r < 25; r = r + 1) begin
                for (c = 0; c < 80; c = c + 1) begin
                    ch = vram[((crt_start + r * 80 + c) & 11'h7FF) * 2];
                    $write("%c", (ch >= 8'h20 && ch < 8'h7F) ? ch : 8'h2E);
                end
                $write("|\n");
            end
        end
    endtask

    // Time from a clock count: simulators disagree on $time units.
    integer cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;
    function integer now_ms;
        input dummy;
        now_ms = cyc / 42955;
    endfunction

    // +iotrace_ms=N: print every I/O access from N ms on (first 300)
    integer iotrace_ms, io_n;
    initial begin
        io_n = 0;
        if (!$value$plusargs("iotrace_ms=%d", iotrace_ms)) iotrace_ms = -1;
        #1 if (iotrace_ms >= 0) $display("I/O trace from %0d ms", iotrace_ms);
    end
    always @(posedge clk)
        // on the registered acknowledge (a combinational wire read across the hierarchy is not
        // reliable under Verilator's scheduling)
        if (iotrace_ms >= 0 && now_ms(0) >= iotrace_ms && io_n < 300 && dut.ack_r && dut.bus_io) begin
            io_n = io_n + 1;
            $display("[%0d ms] io %s %04h %02h  (CS:IP %04h:%04h)", now_ms(0), dut.bus_we ? "out" : "in ",
                     dut.bus_addr[15:0], dut.bus_we ? dut.bus_wdata : dut.bus_rdata,
                     dut.cpu.biu.biu_register_cs, dut.cpu.biu.pfq_addr_out);
        end

    reg [7:0] post_d = 8'h00;
    always @(posedge clk) begin
        if (post != post_d) begin
            $display("[%0d ms] POST %02h", now_ms(0), post);
            post_d <= post;
        end
        if (com_tx_valid) $write("%c", com_tx_data);
    end

    // ---------------------------------------------------------------- keyboard
    // +type=<text> starts typing at +type_ms (default 25000); "~" is Enter. Set 1 codes through
    // the PPI, as the M3 translator will send them.
    function [7:0] set1;
        input [7:0] c;
        case (c)
            "a": set1 = 8'h1E; "b": set1 = 8'h30; "c": set1 = 8'h2E; "d": set1 = 8'h20;
            "e": set1 = 8'h12; "f": set1 = 8'h21; "g": set1 = 8'h22; "h": set1 = 8'h23;
            "i": set1 = 8'h17; "j": set1 = 8'h24; "k": set1 = 8'h25; "l": set1 = 8'h26;
            "m": set1 = 8'h32; "n": set1 = 8'h31; "o": set1 = 8'h18; "p": set1 = 8'h19;
            "q": set1 = 8'h10; "r": set1 = 8'h13; "s": set1 = 8'h1F; "t": set1 = 8'h14;
            "u": set1 = 8'h16; "v": set1 = 8'h2F; "w": set1 = 8'h11; "x": set1 = 8'h2D;
            "y": set1 = 8'h15; "z": set1 = 8'h2C; "1": set1 = 8'h02; "2": set1 = 8'h03;
            "3": set1 = 8'h04; "4": set1 = 8'h05; "5": set1 = 8'h06; "6": set1 = 8'h07;
            "7": set1 = 8'h08; "8": set1 = 8'h09; "9": set1 = 8'h0A; "0": set1 = 8'h0B;
            " ": set1 = 8'h39; "-": set1 = 8'h0C; ".": set1 = 8'h34; "/": set1 = 8'h35;
            "~": set1 = 8'h1C;
            default: set1 = 8'h39;
        endcase
    endfunction

    task kb_send(input [7:0] code);
        begin
            @(posedge clk);
            while (!kb_ready) @(posedge clk);
            kb_code  <= code;
            kb_valid <= 1'b1;
            @(posedge clk);
            kb_valid <= 1'b0;
            repeat (4295 * 20) @(posedge clk);          // 20 ms between scan codes
        end
    endtask

    reg [8*256-1:0] type_str;
    integer type_ms = 25000, tlen, ti;
    reg [7:0] tch;
    initial begin
        if ($value$plusargs("type=%s", type_str)) begin
            if ($value$plusargs("type_ms=%d", type_ms)) ;
            tlen = 0;
            while (tlen < 256 && type_str[8*tlen +: 8] != 8'h00) tlen = tlen + 1;
            wait (cyc >= type_ms * 42955);
            $display("[%0d ms] typing %0d characters", now_ms(0), tlen);
            for (ti = tlen - 1; ti >= 0; ti = ti - 1) begin
                tch = type_str[8*ti +: 8];
                kb_send(set1(tch));
                kb_send(set1(tch) | 8'h80);
            end
        end
    end

    integer ms = 1500;
    initial begin
        if ($value$plusargs("ms=%d", ms)) ;
        repeat (20) @(posedge clk);
        rst = 0;
        #(ms * 1000000.0);
        $display("[%0d ms] end; POST %02h, CS:IP %04h:%04h", now_ms(0), post,
                 dut.cpu.biu.biu_register_cs, dut.cpu.biu.pfq_addr_out);
        dump_screen;
        $finish;
    end
endmodule
