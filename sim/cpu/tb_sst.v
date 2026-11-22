// SingleStepTests 8088 runner for rtl/cpu/cpu86 (vectors from tools/sst.py).
//
// Each test: load memory, reset, let the reset vector and the loader set up the registers and
// far-jump to the test, run the test instruction (its prefixes plus the opcode: P dispatches),
// and stop at the next dispatch at the expected final IP. That is the following instruction;
// MCL86 re-dispatches a REP string opcode for every iteration, so "the next dispatch" alone
// isn't enough. A wrong final IP shows up as a timeout. Then compare registers
// (flags under the opcode's mask) and memory. Memory the test touched goes back to 90h after it,
// since the suite assumes unlisted bytes are NOPs.
//
// Dispatches are seen as the EU's microcode jump into the opcode table, with the opcode on
// PFQ_TOP_BYTE and IP (pfq_addr_out) still pointing at it. The loader ends with a far jump
// (EA), and so does the reset vector, so the test starts after the second EA dispatch.
//
// Flags: MCL86 keeps internal state in the reserved bits of eu_flags (prefix flags, NMI and
// trap bookkeeping). The architectural value is (eu_flags & 0FD5h) | F002h, which is what an
// 8088 shows. Run: make -C sim sst [SST_ARGS="-n 25 --only 00,01"]
`timescale 1ns/1ps
module tb_sst;
    reg clk = 0;
    always #5 clk = ~clk;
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
    integer wait_n = 0;
    integer wait_mask = 1;                      // +waits=N: random 0..N extra cycles per access
    initial if ($value$plusargs("waits=%d", wait_mask)) ;
    // Every address a test loads or writes, so it can go back to 90h afterwards: the suite
    // assumes untouched memory reads as NOP, and our prefetch runs further than the real CPU's.
    integer touched [0:65535];
    integer n_touched = 0;
    always @(posedge clk) begin
        ack_r <= 1'b0;
        if (req && !ack_r) begin
            if (wait_n == 0) begin
                ack_r <= 1'b1;
                if (io)        rdata <= 8'hFF;
                else if (we) begin
                    mem[addr] <= wdata;
                    if (n_touched < 65536) begin touched[n_touched] = addr; n_touched = n_touched + 1; end
                end
                else           rdata <= mem[addr];
                wait_n = $random & wait_mask;
            end else
                wait_n = wait_n - 1;
        end
    end

    // +bustrace: print every bus transfer
    always @(posedge clk)
        if ($test$plusargs("bustrace") && req && ack_r)
            $display("  bus %s %s %05h %02h", io ? "io " : "mem", we ? "W" : "R", addr,
                     we ? wdata : rdata);

    // ---- dispatch detection: the microcode jump to the opcode table ({1, PFQ_TOP_BYTE})
    wire       dispatch = !rst && !cpu.eu.eu_stall_pipeline && cpu.eu.eu_opcode_type == 3'h1 &&
                          cpu.eu.eu_jump_boolean && cpu.eu.eu_opcode_jump_src == 3'h1;
    wire [7:0] disp_op  = cpu.eu.PFQ_TOP_BYTE;

    // ---- vectors
    integer fd, r, a, v, i, k;
    reg [8*16-1:0]  tok;
    reg [8*16-1:0]  tfile;
    reg [8*80-1:0]  tname;
    integer tidx, p_need, fmask;
    integer exp_r [0:13];
    integer f_addr [0:4095];
    integer f_val  [0:4095];
    integer f_n;
    integer tests = 0, passed = 0, failed = 0, timeouts = 0;
    integer ea_seen, cnt, cyc, done, bad, shown = 0;
    reg [15:0] got_ip;
    reg [15:0] got [0:13];
    reg [8*4-1:0] rn [0:13];
    reg [8*16-1:0] last_file = "";
    integer file_pass = 0, file_fail = 0;
    reg [8*400-1:0] file_line;
    reg [8*256-1:0] vecfile;

    initial begin
        rn[0]="ax"; rn[1]="bx"; rn[2]="cx"; rn[3]="dx"; rn[4]="sp"; rn[5]="bp"; rn[6]="si";
        rn[7]="di"; rn[8]="cs"; rn[9]="ds"; rn[10]="es"; rn[11]="ss"; rn[12]="ip"; rn[13]="fl";
        for (i = 0; i < (1<<20); i = i + 1) mem[i] = 8'h90;
        if (!$value$plusargs("vec=%s", vecfile)) vecfile = "build/sst.vec";
        fd = $fopen(vecfile, "r");
        if (fd == 0) begin $display("no build/sst.vec (run tools/sst.py gen)"); $finish; end
        forever begin
            r = $fscanf(fd, "%s", tok);
            if (r != 1 || tok == "Z") begin
                if (last_file != "") $display("  %0s: %0d pass, %0d fail", last_file, file_pass, file_fail);
                $display("SST: %0d tests, %0d passed, %0d failed (%0d timeouts)", tests, passed, failed, timeouts);
                if (failed == 0) $display("PASS"); else $display("FAILED");
                $finish;
            end
            if (tok == "T") begin
                r = $fscanf(fd, "%s %d %s", tfile, tidx, tname);
                f_n = 0;
                if (tfile != last_file) begin
                    if (last_file != "") $display("  %0s: %0d pass, %0d fail", last_file, file_pass, file_fail);
                    last_file = tfile; file_pass = 0; file_fail = 0;
                end
            end else if (tok == "P") r = $fscanf(fd, "%h", p_need);
            else if (tok == "K") r = $fscanf(fd, "%h", fmask);
            else if (tok == "M") begin
                r = $fscanf(fd, "%h %h", a, v);
                mem[a] = v;
                if (n_touched < 65536) begin touched[n_touched] = a; n_touched = n_touched + 1; end
            end
            else if (tok == "R") begin
                for (i = 0; i < 14; i = i + 1) r = $fscanf(fd, "%h", exp_r[i]);
            end else if (tok == "F") begin
                r = $fscanf(fd, "%h %h", a, v);
                f_addr[f_n] = a; f_val[f_n] = v; f_n = f_n + 1;
            end else if (tok == "E") begin
                run_test;
            end
        end
    end

    task run_test;
        begin
            tests = tests + 1;
            rst = 1;
            repeat (4) @(posedge clk);
            rst = 0;
            ea_seen = 0; cnt = 0; cyc = 0; done = 0;
            while (!done && cyc < 30000) begin
                @(posedge clk);
                cyc = cyc + 1;
                if (dispatch) begin
                    if (ea_seen < 2) begin
                        if (disp_op == 8'hEA) ea_seen = ea_seen + 1;
                    end else if (cnt >= p_need && cpu.biu.pfq_addr_out == exp_r[12][15:0]) begin
                        done = 1;
                        got_ip = cpu.biu.pfq_addr_out;
                    end else
                        cnt = cnt + 1;
                end
            end
            got[0] = cpu.eu.eu_register_ax; got[1] = cpu.eu.eu_register_bx;
            got[2] = cpu.eu.eu_register_cx; got[3] = cpu.eu.eu_register_dx;
            got[4] = cpu.eu.eu_register_sp; got[5] = cpu.eu.eu_register_bp;
            got[6] = cpu.eu.eu_register_si; got[7] = cpu.eu.eu_register_di;
            got[8] = cpu.biu.biu_register_cs; got[9] = cpu.biu.biu_register_ds;
            got[10] = cpu.biu.biu_register_es; got[11] = cpu.biu.biu_register_ss;
            got[12] = got_ip;                            // the NOP's own address
            got[13] = (cpu.eu.eu_flags & 16'h0FD5) | 16'hF002;
            bad = 0;
            if (!done) bad = 1;
            for (i = 0; i < 13; i = i + 1) if (got[i] != exp_r[i]) bad = 1;
            if ((got[13] & fmask) != (exp_r[13] & fmask)) bad = 1;
            for (i = 0; i < f_n; i = i + 1) if (mem[f_addr[i]] != f_val[i]) bad = 1;
            if (bad) begin
                failed = failed + 1; file_fail = file_fail + 1;
                if (!done) timeouts = timeouts + 1;
                if (shown < 40) begin
                    shown = shown + 1;
                    $write("FAIL %0s #%0d %0s%0s:", tfile, tidx, tname, done ? "" : " (TIMEOUT)");
                    for (i = 0; i < 13; i = i + 1)
                        if (got[i] != exp_r[i]) $write(" %0s=%04h(exp %04h)", rn[i], got[i], exp_r[i][15:0]);
                    if ((got[13] & fmask) != (exp_r[13] & fmask))
                        $write(" fl=%04h(exp %04h mask %04h)", got[13], exp_r[13][15:0], fmask[15:0]);
                    k = 0;
                    for (i = 0; i < f_n; i = i + 1)
                        if (mem[f_addr[i]] != f_val[i] && k < 4) begin
                            $write(" [%05h]=%02h(exp %02h)", f_addr[i], mem[f_addr[i]], f_val[i][7:0]);
                            k = k + 1;
                        end
                    $write("\n");
                end
            end else begin
                passed = passed + 1; file_pass = file_pass + 1;
            end
            rst = 1;                                    // hold the CPU while the next test loads
            @(posedge clk);
            for (i = 0; i < n_touched; i = i + 1) mem[touched[i]] = 8'h90;
            n_touched = 0;
        end
    endtask
endmodule
