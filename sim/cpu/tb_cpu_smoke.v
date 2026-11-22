// CPU smoke test: rtl/cpu/cpu86 against 1 MB of RAM with a random-latency bus; checks the OUTs
// that sim/cpu/smoke.asm makes and the memory word it writes.
`timescale 1ns/1ps
module tb_cpu_smoke;
    reg clk = 0;
    always #11.64 clk = ~clk;
    reg rst = 1;

    wire        req, we, io, inta, second, ack;
    wire [19:0] addr;
    wire [7:0]  wdata;
    reg  [7:0]  rdata;
    reg         ack_r = 0;
    assign ack = ack_r;

    cpu86 cpu (.clk(clk), .rst(rst), .turbo(1'b1), .cc_div(8'd6), .nmi(1'b0), .intr(1'b0),
               .bus_req(req), .bus_addr(addr), .bus_we(we), .bus_io(io), .bus_inta(inta),
               .bus_second(second), .bus_wdata(wdata), .bus_ack(ack), .bus_rdata(rdata));

    reg [7:0] mem [0:(1<<20)-1];
    integer i, errors = 0, outs = 0, wait_n = 0, cycles = 0;
    reg [7:0] out_v [0:3];
    initial begin
        for (i = 0; i < (1<<20); i = i + 1) mem[i] = 8'h00;
        $readmemh("cpu/smoke.hex", mem);
    end

    // Bus: acknowledge after 0-3 extra cycles
    always @(posedge clk) begin
        ack_r <= 1'b0;
        cycles = cycles + 1;
        if (req && !ack_r) begin
            if (wait_n == 0) begin
                ack_r <= 1'b1;
                if (io) begin
                    if (we) begin
                        $display("  OUT %02h <- %02h", addr[7:0], wdata);
                        if (addr[7:4] == 4'h8) out_v[addr[1:0]] = wdata;
                        outs = outs + 1;
                    end else
                        rdata <= 8'hFF;
                end else if (we)
                    mem[addr] <= wdata;
                else
                    rdata <= mem[addr];
                wait_n = $random & 3;
            end else
                wait_n = wait_n - 1;
        end
    end

    initial begin
        repeat (10) @(posedge clk);
        rst = 0;
        while (outs < 4 && cycles < 200000) @(posedge clk);
        if (out_v[0] !== 8'h68) begin $display("FAIL out80 %02h", out_v[0]); errors = errors + 1; end
        if (out_v[1] !== 8'h05) begin $display("FAIL out81 %02h", out_v[1]); errors = errors + 1; end
        if (out_v[2] !== 8'h68) begin $display("FAIL out82 %02h", out_v[2]); errors = errors + 1; end
        if (out_v[3] !== 8'hAA) begin $display("FAIL out83 %02h", out_v[3]); errors = errors + 1; end
        if (mem[20'h200] !== 8'h68 || mem[20'h201] !== 8'h24) begin
            $display("FAIL mem[200] = %02h%02h", mem[20'h201], mem[20'h200]); errors = errors + 1;
        end
        $display("%0d core cycles", cycles);
        if (errors == 0) $display("PASS"); else $display("FAILED: %0d", errors);
        $finish;
    end
endmodule
