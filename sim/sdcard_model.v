// Behavioral SD card in SPI mode (mode 0: sample MOSI on SCLK rising, change MISO on falling).
//
// Commands: CMD0, CMD8 (v2 card), CMD55 + ACMD41 (ready after two tries), CMD58 (OCR with CCS =
// SDHC), CMD16, CMD17/CMD18 (single/multiple block read; CMD12 stops), CMD24/CMD25 (single/
// multiple block write: FEh / FCh tokens, FDh stops). Others answer R1 = 04 (illegal). SDHC=1: block addresses; SDHC=0: byte addresses (SDSC).
// The image is mem[0..]; testbenches fill it with $fread. Unwritten sectors read as zero.
`timescale 1ns/1ps
module sdcard_model #(
    parameter SDHC  = 0,
    parameter BYTES = 64 * 1024 * 1024
) (
    input  wire sclk,
    input  wire cs_n,
    input  wire mosi,
    output reg  miso
);
    reg [7:0] mem [0:BYTES-1];
    integer   reads = 0, writes = 0, errors = 0;

    reg [7:0] rx;
    integer   bitn = 0;
    reg [7:0] tx = 8'hFF;
    reg [7:0] q [0:4095];                   // bytes queued to send (a multi-block read keeps 2 blocks)
    integer   qh = 0, qt = 0;
    reg [7:0] cmd [0:5];
    integer   cn = 0;
    reg       app = 0, idle = 1;
    integer   acmd41_tries = 0;
    // write state
    integer   wstate = 0, wn = 0, waddr = 0;
    reg       mwrite = 0, mread = 0;
    integer   raddr = 0;
    integer   mreads = 0, mwrites = 0;          // multi-block commands seen

    task push_block(input integer a);           // a data block as a read sends it
        integer k;
        begin
            push(8'hFF); push(8'hFE);
            for (k = 0; k < 512; k = k + 1) push((a + k < BYTES) ? mem[a + k] : 8'h00);
            push(8'h12); push(8'h34);
            reads = reads + 1;
        end
    endtask

    initial miso = 1'b1;

    task push(input [7:0] b);
        begin q[qt % 4096] = b; qt = qt + 1; end
    endtask

    function [31:0] arg;
        input dummy;
        arg = {cmd[1], cmd[2], cmd[3], cmd[4]};
    endfunction

    task command;
        integer a, k;
        reg [5:0] c;
        begin
            c = cmd[0][5:0];
            push(8'hFF);                    // NCR: one byte of delay
            if (app && c == 6'd41) begin
                acmd41_tries = acmd41_tries + 1;
                if (acmd41_tries >= 2) idle = 0;
                push(idle ? 8'h01 : 8'h00);
                app = 0;
            end else begin
                app = 0;
                case (c)
                    6'd0:  begin idle = 1; acmd41_tries = 0; push(8'h01); end
                    6'd8:  begin push(8'h01); push(8'h00); push(8'h00); push(8'h01); push(cmd[4]); end
                    6'd55: begin app = 1; push(idle ? 8'h01 : 8'h00); end
                    6'd58: begin
                        push(idle ? 8'h01 : 8'h00);
                        push(SDHC ? 8'hC0 : 8'h80); push(8'hFF); push(8'h80); push(8'h00);
                    end
                    6'd16: push(8'h00);
                    6'd17: begin
                        a = SDHC ? arg(0) * 512 : arg(0);
                        push(8'h00);
                        push(8'hFF); push(8'hFF);
                        push(8'hFE);
                        for (k = 0; k < 512; k = k + 1)
                            push((a + k < BYTES) ? mem[a + k] : 8'h00);
                        push(8'h12); push(8'h34);   // CRC (not checked in SPI mode)
                        reads = reads + 1;
                    end
                    6'd24, 6'd25: begin
                        waddr  = SDHC ? arg(0) * 512 : arg(0);
                        mwrite = (c == 6'd25);
                        if (mwrite) mwrites = mwrites + 1;
                        push(8'h00);
                        wstate = 1;
                    end
                    6'd18: begin                        // blocks follow until CMD12
                        raddr = SDHC ? arg(0) * 512 : arg(0);
                        push(8'h00);
                        push_block(raddr); raddr = raddr + 512;
                        mread = 1;
                        mreads = mreads + 1;
                    end
                    6'd12: begin                        // stop: a stuff byte, R1, busy
                        mread = 0;
                        qh = qt;
                        push(8'hFF); push(8'h00); push(8'h00); push(8'h00);
                    end
                    default: push(8'h04);
                endcase
            end
        end
    endtask

    task got_byte(input [7:0] b);
        begin
            if (mread && qt - qh < 520) begin           // keep a multi-block read flowing
                push_block(raddr); raddr = raddr + 512;
            end
            if (wstate == 1) begin                      // waiting for a data token
                if (b == 8'hFE || (mwrite && b == 8'hFC)) begin wstate = 2; wn = 0; end
                else if (mwrite && b == 8'hFD) begin    // stop: busy a moment
                    push(8'h00); push(8'h00);
                    mwrite = 0; wstate = 0;
                end
            end else if (wstate == 2) begin             // data, then 2 CRC bytes
                if (wn < 512 && waddr + wn < BYTES) mem[waddr + wn] = b;
                wn = wn + 1;
                if (wn == 514) begin
                    push(8'h05);                        // data accepted
                    push(8'h00); push(8'h00); push(8'h00); push(8'h00);   // busy
                    writes = writes + 1;
                    if (mwrite) begin wstate = 1; waddr = waddr + 512; end
                    else wstate = 0;
                end
            end else if (cn == 0) begin
                if (b[7:6] == 2'b01) begin cmd[0] = b; cn = 1; end
            end else begin
                cmd[cn] = b;
                cn = cn + 1;
                if (cn == 6) begin cn = 0; command; end
            end
        end
    endtask

    always @(posedge sclk) if (!cs_n) begin
        rx = {rx[6:0], mosi};
        bitn = bitn + 1;
        if (bitn == 8) begin
            bitn = 0;
            got_byte(rx);
        end
    end

    always @(negedge sclk) if (!cs_n) begin
        if (bitn == 0) begin
            if (qh != qt) begin tx = q[qh % 4096]; qh = qh + 1; end
            else tx = 8'hFF;
            miso = tx[7];
        end else
            miso = tx[7 - bitn];
    end

    // CS high: abandon the byte in progress; MISO idles high. (The first bit of the next byte
    // must be on MISO before the first rising edge, so it is set when CS goes low too.)
    always @(posedge cs_n) begin bitn = 0; miso = 1'b1; qh = qt; end   // a real card drops it
    always @(negedge cs_n) begin
        bitn = 0;
        if (qh != qt) begin tx = q[qh % 4096]; qh = qh + 1; end else tx = 8'hFF;
        miso = tx[7];
    end
endmodule
