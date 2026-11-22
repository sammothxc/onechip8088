// System simulation: xt_core (CPU + chipset) with behavioral memory, running the real BIOS.
//
// Memory: 1 MB at the CPU's addresses (the SDRAM space; its write protection is xt_core's job)
// and the 4 KB text VRAM, both answering in 1-3 clocks. fw/build/bios.bin is loaded at FC000.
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

    // a crude blanking signal for 3DAh: vertical blank 10% of a 60 Hz frame
    integer vcount = 0;
    reg     vblank = 0;
    always @(posedge clk) begin
        vcount <= (vcount == 715909) ? 0 : vcount + 1;
        vblank <= (vcount > 644318);
    end

    xt_core dut (
        .clk (clk), .rst (rst), .tick_pit (tick), .turbo (1'b1), .cc_div (8'd6),
        .m_req (m_req), .m_we (m_we), .m_space (m_space), .m_addr (m_addr), .m_wdata (m_wdata),
        .m_be (m_be), .m_ack (m_ack), .m_rdata (m_rdata),
        .kb_valid (1'b0), .kb_code (8'h00), .kb_ready (kb_ready), .spk (spk),
        .com_tx_valid (com_tx_valid), .com_tx_data (com_tx_data), .com_tx_ready (1'b1),
        .com_rx_valid (1'b0), .com_rx_data (8'h00), .com_rx_ready (),
        .crt_start (crt_start), .crt_cursor (crt_cursor), .crt_cur_start (crt_cs),
        .crt_cur_end (crt_ce), .crt_ctl (crt_ctl), .vid_vblank (vblank),
        .vid_blank (vblank || vcount[4]),
        .dev_cs (), .dev_a (), .dev_wr (), .dev_rd (), .dev_din (), .dev_dout (8'hFF),
        .irq_ext (6'd0), .post (post), .cpu_halted_dbg ()
    );

    // ---------------------------------------------------------------- memory
    reg [7:0] ram  [0:(1<<20)-1];
    reg [7:0] vram [0:4095];
    integer i, wn = 0;
    initial begin
        for (i = 0; i < (1<<20); i = i + 1) ram[i] = 8'h00;
        for (i = 0; i < 4096; i = i + 2) begin vram[i] = 8'h20; vram[i+1] = 8'h07; end
        $readmemh("build/bios.hex", ram, 20'hFC000);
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

    reg [7:0] post_d = 8'h00;
    always @(posedge clk) begin
        if (post != post_d) begin
            $display("[%0t ms] POST %02h", $time / 1000000, post);
            post_d <= post;
        end
        if (com_tx_valid) $write("%c", com_tx_data);
    end

    integer ms = 1500;
    initial begin
        if ($value$plusargs("ms=%d", ms)) ;
        repeat (20) @(posedge clk);
        rst = 0;
        #(ms * 1000000.0);
        $display("[%0t ms] end; POST %02h, CS:IP %04h:%04h", $time / 1000000, post,
                 dut.cpu.biu.biu_register_cs, dut.cpu.biu.pfq_addr_out);
        dump_screen;
        $finish;
    end
endmodule
