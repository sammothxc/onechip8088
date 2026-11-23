// ne2k.v against the access sequences of ELKS's ne2k driver (ne2k-asm.S): probe, reset, PROM
// read, init, receive (broadcast accepted; other MAC and bad CRC dropped), transmit.
`timescale 1ns/1ps
module tb_ne2k;
    reg clk = 0; always #5 clk = ~clk;
    reg rst = 1, soft_rst = 0;

    reg        io_cs = 0, io_we = 0, io_wr = 0, io_rd = 0;
    reg  [4:0] io_a = 0;
    reg  [7:0] io_din = 0;
    wire [7:0] io_dout;
    wire       io_wait, irq;
    wire       m_req, m_we; wire [23:0] m_addr; wire [15:0] m_wdata; wire [1:0] m_be;
    reg        m_ack = 0; reg [15:0] m_rdata = 0;
    reg        rx_valid = 0, rx_first = 0, rx_end = 0, rx_good = 0; reg [7:0] rx_data = 0;
    wire       tx_req, tx_valid, tx_last; wire [7:0] tx_data; reg tx_pop = 0;

    ne2k #(.MEM_BASE(24'h088000), .MAC(48'h020C8800000F)) dut (.soft_rst (soft_rst),
        .clk (clk), .rst (rst), .io_cs (io_cs), .io_we (io_we), .io_a (io_a), .io_wr (io_wr),
        .io_rd (io_rd), .io_din (io_din), .io_dout (io_dout), .io_wait (io_wait), .irq (irq),
        .m_req (m_req), .m_we (m_we), .m_addr (m_addr), .m_wdata (m_wdata), .m_be (m_be),
        .m_ack (m_ack), .m_rdata (m_rdata),
        .rx_valid (rx_valid), .rx_first (rx_first), .rx_data (rx_data), .rx_end (rx_end),
        .rx_good (rx_good), .tx_req (tx_req), .tx_valid (tx_valid), .tx_data (tx_data),
        .tx_last (tx_last), .tx_pop (tx_pop));

    // card memory: 64 KB as 32K words at MEM_BASE, 4-cycle latency
    reg [15:0] mem [0:32767];
    integer lat = 0;
    always @(posedge clk) begin
        m_ack <= 1'b0;
        if (m_req && !m_ack) begin
            if (lat == 3) begin
                lat <= 0; m_ack <= 1'b1;
                if (m_we) begin
                    if (m_be[0]) mem[m_addr - 24'h088000][7:0]  <= m_wdata[7:0];
                    if (m_be[1]) mem[m_addr - 24'h088000][15:8] <= m_wdata[15:8];
                end
                m_rdata <= mem[m_addr - 24'h088000];
            end else lat <= lat + 1;
        end
    end
    function [7:0] cmem(input [15:0] a); cmem = a[0] ? mem[a[15:1]][15:8] : mem[a[15:1]][7:0]; endfunction

    integer errors = 0;
    task check(input [255:0] what, input integer got, input integer want);
        if (got !== want) begin errors = errors + 1; $display("FAIL %0s: got %h want %h", what, got, want); end
    endtask

    // an ISA I/O cycle, held while io_wait
    task iow(input [4:0] a, input [7:0] d);
        begin
            @(posedge clk); io_cs <= 1; io_we <= 1; io_a <= a; io_din <= d;
            @(posedge clk); while (io_wait) @(posedge clk);
            io_wr <= 1; @(posedge clk); io_wr <= 0; io_cs <= 0;
        end
    endtask
    task ior(input [4:0] a, output [7:0] d);
        begin
            @(posedge clk); io_cs <= 1; io_we <= 0; io_a <= a;
            @(posedge clk); while (io_wait) @(posedge clk);
            #1 d = io_dout;
            io_rd <= 1; @(posedge clk); io_rd <= 0; io_cs <= 0;
        end
    endtask

    // a link frame on the decoded stream: channel byte, payload, 2 (fake) CRC bytes
    reg [7:0] f [0:1599];
    task rx_frame(input integer n, input good, input [7:0] chan);
        integer i;
        begin
            @(posedge clk); rx_valid <= 1; rx_first <= 1; rx_data <= chan;
            @(posedge clk); rx_valid <= 0; rx_first <= 0;
            for (i = 0; i < n + 2; i = i + 1) begin
                repeat (20) @(posedge clk);           // (really ~200 clocks per byte)
                rx_valid <= 1; rx_data <= (i < n) ? f[i] : 8'hAA;
                @(posedge clk); rx_valid <= 0;
            end
            @(posedge clk); rx_end <= 1; rx_good <= good;
            @(posedge clk); rx_end <= 0;
            repeat (200) @(posedge clk);
        end
    endtask

    // the bridge: take channel-2 bytes while tx_req or mid-frame
    reg [7:0] txb [0:1599];
    integer txn = 0, txframes = 0;
    reg in_tx = 0;
    integer slow = 0, slow_k = 0;       // the bridge takes a byte every `slow` clocks (0: every one)
    always @(posedge clk) begin
        tx_pop <= 1'b0;
        slow_k <= (slow_k >= slow) ? 0 : slow_k + 1;
        if ((tx_req || in_tx) && tx_valid && !tx_pop && slow_k == 0) begin
            tx_pop <= 1'b1; txb[txn] <= tx_data; txn <= txn + 1; in_tx <= 1;
            if (tx_last) begin in_tx <= 0; txframes <= txframes + 1; end
        end
    end

    reg [7:0] d;
    integer i;
    initial begin
        repeat (5) @(posedge clk); rst = 0; repeat (5) @(posedge clk);

        // reset (ne2k_reset): read then write the reset port, wait for ISR.RST
        ior(5'h1F, d); iow(5'h1F, d);
        ior(5'h07, d); check("ISR.RST after reset", d & 8'h80, 8'h80);
        iow(5'h00, 8'h21);
        // probe: CR = 20h must read back neither 00 nor FF
        iow(5'h00, 8'h20); ior(5'h00, d); check("probe CR", (d == 8'h00 || d == 8'hFF), 0);

        // ne2k_get_hw_addr: base init, monitor/loopback, read 32 bytes of PROM from 0
        iow(5'h00, 8'h21); iow(5'h0E, 8'h49); iow(5'h0A, 0); iow(5'h0B, 0);
        iow(5'h0F, 0); iow(5'h07, 8'hFF); iow(5'h0C, 8'h20); iow(5'h0D, 8'h02);
        iow(5'h08, 0); iow(5'h09, 0); iow(5'h0A, 32); iow(5'h0B, 0); iow(5'h00, 8'h0A);
        for (i = 0; i < 32; i = i + 1) begin
            ior((i & 1) ? 5'h11 : 5'h10, d);         // word reads arrive as 310h, 311h
            if (i < 12) check("PROM", d, (48'h020C8800000F >> (8 * (5 - i / 2))) & 8'hFF);
            if (i == 14 || i == 15) check("PROM 57h", d, 8'h57);
        end
        ior(5'h07, d); check("ISR.RDC after PROM", d & 8'h40, 8'h40);
        iow(5'h07, 8'h40);

        // ne2k_init + rx_init + start
        iow(5'h0C, 8'h04); iow(5'h0D, 8'h02); iow(5'h01, 8'h46); iow(5'h02, 8'h80);
        iow(5'h03, 8'h46);                            // BNRY
        iow(5'h00, 8'h61); iow(5'h07, 8'h47); iow(5'h00, 8'h21);   // page 1: CURR = 47h
        iow(5'h04, 8'h40); iow(5'h0F, 8'h1F); iow(5'h07, 8'hFF);
        iow(5'h00, 8'h22); iow(5'h0D, 8'h00);         // start, normal transmit

        // receive: a broadcast ARP (42 bytes) -> accepted at 4700h, padded to 60
        for (i = 0; i < 42; i = i + 1) f[i] = (i < 6) ? 8'hFF : i;
        rx_frame(42, 1, 8'd2);
        ior(5'h07, d); check("ISR.PRX", d & 8'h01, 8'h01);
        check("irq", irq, 1);
        iow(5'h00, 8'h62); ior(5'h07, d); iow(5'h00, 8'h22);
        check("CURR after one frame", d, 8'h48);
        check("hdr status", cmem(16'h4700), 8'h21);
        check("hdr next", cmem(16'h4701), 8'h48);
        check("hdr count lo", cmem(16'h4702), 64);
        check("hdr count hi", cmem(16'h4703), 0);
        for (i = 0; i < 42; i = i + 1) check("rx data", cmem(16'h4704 + i), f[i]);
        iow(5'h07, 8'h01);
        // read the header back through remote DMA, the way the driver does
        iow(5'h08, 8'h00); iow(5'h09, 8'h47); iow(5'h0A, 4); iow(5'h0B, 0); iow(5'h00, 8'h0A);
        ior(5'h10, d); check("dma hdr status", d, 8'h21);
        ior(5'h11, d); check("dma hdr next", d, 8'h48);
        ior(5'h10, d); ior(5'h11, d);
        iow(5'h07, 8'h40);

        // a frame for another MAC: dropped
        f[0] = 8'h02; f[1] = 8'h11; f[2] = 8'h22; f[3] = 8'h33; f[4] = 8'h44; f[5] = 8'h55;
        rx_frame(60, 1, 8'd2);
        iow(5'h00, 8'h62); ior(5'h07, d); iow(5'h00, 8'h22);
        check("CURR after other-MAC frame", d, 8'h48);
        // ours, but a bad CRC: dropped
        f[0] = 8'h02; f[1] = 8'h0C; f[2] = 8'h88; f[3] = 8'h00; f[4] = 8'h00; f[5] = 8'h0F;
        rx_frame(60, 0, 8'd2);
        iow(5'h00, 8'h62); ior(5'h07, d); iow(5'h00, 8'h22);
        check("CURR after bad CRC", d, 8'h48);
        // a channel-0 frame isn't the card's
        rx_frame(60, 1, 8'd0);
        iow(5'h00, 8'h62); ior(5'h07, d); iow(5'h00, 8'h22);
        check("CURR after channel 0", d, 8'h48);
        // ours, 1000 bytes: accepted, 4 pages
        for (i = 6; i < 1000; i = i + 1) f[i] = i * 7;
        rx_frame(1000, 1, 8'd2);
        iow(5'h00, 8'h62); ior(5'h07, d); iow(5'h00, 8'h22);
        check("CURR after 1000 bytes", d, 8'h4C);
        for (i = 0; i < 1000; i = i + 1) check("rx 1000", cmem(16'h4804 + i), f[i]);

        // transmit 60 bytes from 4000h: remote write, TBCR, TXP
        iow(5'h08, 8'h00); iow(5'h09, 8'h40); iow(5'h0A, 60); iow(5'h0B, 0); iow(5'h00, 8'h12);
        for (i = 0; i < 60; i = i + 1) iow((i & 1) ? 5'h11 : 5'h10, 8'hA0 ^ i);
        ior(5'h07, d); check("ISR.RDC after write", d & 8'h40, 8'h40);
        iow(5'h07, 8'h40);
        iow(5'h04, 8'h40); iow(5'h05, 60); iow(5'h06, 0); iow(5'h00, 8'h26);
        repeat (2000) @(posedge clk);
        check("tx frames", txframes, 1);
        check("tx bytes", txn, 60);
        for (i = 0; i < 60; i = i + 1) check("tx data", txb[i], 8'hA0 ^ i);
        ior(5'h07, d); check("ISR.PTX", d & 8'h02, 8'h02);
        ior(5'h04, d); check("TSR", d, 8'h01);
        ior(5'h00, d); check("CR.TXP cleared", d & 8'h04, 0);

        // the PC resets in the middle of a transmit: the bridge must still get a last byte
        slow = 50; txn = 0; txframes = 0;
        iow(5'h04, 8'h40); iow(5'h05, 200); iow(5'h06, 0); iow(5'h00, 8'h26);
        wait (txn == 20);
        @(posedge clk); soft_rst <= 1; repeat (3) @(posedge clk); soft_rst <= 0;
        repeat (3000) @(posedge clk);
        check("aborted frame closed", txframes, 1);
        check("bridge not inside a frame", in_tx, 0);
        check("aborted frame length", (txn > 20 && txn < 24), 1);
        // re-init after the reset, then a clean 60-byte transmit
        slow = 0;
        iow(5'h00, 8'h21); iow(5'h0E, 8'h49); iow(5'h0C, 8'h04); iow(5'h0D, 8'h00);
        iow(5'h01, 8'h46); iow(5'h02, 8'h80); iow(5'h03, 8'h46); iow(5'h04, 8'h40);
        iow(5'h00, 8'h22);
        txn = 0; txframes = 0;
        iow(5'h04, 8'h40); iow(5'h05, 60); iow(5'h06, 0); iow(5'h00, 8'h26);
        repeat (2000) @(posedge clk);
        check("tx after reset: frames", txframes, 1);
        check("tx after reset: bytes", txn, 60);
        for (i = 0; i < 60; i = i + 1) check("tx after reset: data", txb[i], 8'hA0 ^ i);

        $display("tb_ne2k: %0s (%0d errors)", errors ? "FAILED" : "PASSED", errors);
        $finish;
    end
    initial begin #20000000 $display("tb_ne2k: TIMEOUT"); $finish; end
endmodule
