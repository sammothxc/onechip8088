// The CPU as an 80186: Next186 (rtl/ext/next186, LGPL-2.1+, fetched by tools/fetch_next186.sh)
// behind a bus interface unit for xt_core's byte bus. Same ports as cpu86.v (MCL86); xt_core picks
// one with `ifdef CPU_NEXT186.
//
// Next186 runs one step per clock with CE high. Each step it decodes, combinationally, what it
// needs: a 6-byte instruction window at IADDR (INSTR[7:0] first) when it takes an instruction
// (IFETCH, consuming ISIZE bytes), and a data access (MREQ/IORQ, WORD, WR, ADDR, DOUT -> DIN) or
// an interrupt acknowledge (INTA: the vector arrives on DIN). This BIU holds CE low until the
// step can complete: the window is full, the access is done.
//
// Timing: the core's paths are ~38 ns on the EP1C12, so CE is high at most every other clock
// (ph) and everything between the core and this BIU's slow side moves only on ph cycles, giving
// those paths two 23.3 ns clocks (a multicycle constraint in the SDC). The bus side (byte cycles
// to xt_core) runs every clock.
//
// The bus (as cpu86): hold bus_req with addr/we/io/inta/second/wdata until bus_ack pulses; read
// data comes with bus_ack. Memory at an even address moves a word per cycle (bus_wide, the high
// byte on bus_wdata_hi / bus_rdata_hi): instruction prefetch and aligned word accesses. Odd
// words, I/O words (port and port + 1, as on an 8-bit ISA bus) and byte accesses go byte by
// byte; an interrupt acknowledge is two INTA cycles (vector on the second). Instruction bytes
// are prefetched into the queue whenever no data access is waiting.
//
// Not used: turbo and cc_div (no 8088-timing mode), LOCK. Addresses wrap at 1 MB (A20 off).
// dbg_cs/dbg_ip report the linear instruction address as segment:offset (IADDR / 16, IADDR % 16).
module next186_cpu (
    input  wire        clk,
    input  wire        rst,
    input  wire        turbo,
    input  wire [7:0]  cc_div,
    input  wire        nmi,
    input  wire        intr,

    output reg         bus_req,
    output reg  [19:0] bus_addr,
    output reg         bus_we,
    output reg         bus_io,
    output reg         bus_inta,
    output reg         bus_second,
    output reg  [7:0]  bus_wdata,
    input  wire        bus_ack,
    input  wire [7:0]  bus_rdata,
    output reg         bus_wide,            // a 16-bit memory cycle (even address)
    output reg  [7:0]  bus_wdata_hi,
    input  wire [7:0]  bus_rdata_hi,

    output wire [15:0] dbg_cs,
    output wire [15:0] dbg_ip
);
    // ------------------------------------------------------------------ the core
    wire [20:0] ADDR, IADDR;
    wire [15:0] DOUT;
    reg  [15:0] din;
    wire [47:0] INSTR;
    wire        MREQ, IORQ, INTA, WR, WORD, LOCK, IFETCH, FLUSH, HALT;
    wire [2:0]  ISIZE;
    wire        ce;

    Next186_CPU core (
        .ADDR (ADDR), .DIN (din), .DOUT (DOUT), .CLK (clk), .CE (ce), .INTR (intr), .NMI (nmi),
        .RST (rst), .MREQ (MREQ), .IORQ (IORQ), .INTA (INTA), .WR (WR), .WORD (WORD),
        .LOCK (LOCK), .IADDR (IADDR), .INSTR (INSTR), .IFETCH (IFETCH), .FLUSH (FLUSH),
        .ISIZE (ISIZE), .HALT (HALT)
    );

    reg  [19:0] dbg_ia;                     // registered on slow edges: the core's outputs get two
    assign dbg_cs = dbg_ia[19:4];           // clocks only inside this module
    assign dbg_ip = {12'd0, dbg_ia[3:0]};

    // ------------------------------------------------------------------ state
    // The core is pipelined: at an instruction step (IFETCH) it executes the instruction it
    // loaded before, ISIZE bytes long, and loads the next one from INSTR, which must hold the
    // bytes at IADDR = IP + ISIZE. So the queue's head (qbase) is the start of the instruction
    // being executed and INSTR is the queue from offset ISIZE; an IFETCH step consumes ISIZE.
    // After a jump (an IFETCH step with FLUSH: IADDR is the target) the queue restarts at IADDR
    // with the window at offset 0 (fresh) until that instruction is loaded. FLUSH without IFETCH
    // means nothing (Next186's own BIU uses it the same way; it is high on many inner steps).
    //
    // Slow state (changes only on edges with ph high, the same edges as CE): everything the core
    // reads or that reads the core. Fast state: the bus handshake, which may complete on any edge
    // (got/got_data hold the byte until the next slow edge takes it).
    reg         ph;                         // the slow phase: CE only when ph
    reg  [7:0]  q [0:15];                   // instruction queue, q[0] at qbase
    reg  [19:0] qbase;
    reg  [4:0]  qn;                         // valid bytes
    reg         fresh;                      // the window is at offset 0 (a new instruction stream)
    reg         rl;                         // this step's FLUSH reload is done
    wire [2:0]  woff = fresh ? 3'd0 : ISIZE;
    assign INSTR = {q[woff + 5], q[woff + 4], q[woff + 3], q[woff + 2], q[woff + 1], q[woff]};

    reg         op_busy, op_done;           // the current step's data access / INTA
    reg         op_inta, op_io, op_wr, op_word, op_k;
    reg  [19:0] op_addr;
    reg  [15:0] op_wdata;

    reg         cyc_op;                     // the bus cycle in flight is the op's (else a fetch)
    reg  [19:0] f_addr;                     // address of a fetch in flight
    reg         f_wide;                     // ... and whether it brings two bytes
    reg         op_wide;                    // the data access is one 16-bit cycle
    reg         got;                        // (fast) a bus cycle finished: got_data(_hi)
    reg  [7:0]  got_data, got_hi;

    // ------------------------------------------------------------------ the step's readiness
    // (Nothing here compares IADDR: it comes late out of the core's ALU.)
    wire        req   = MREQ | IORQ | INTA;
    wire        jump  = FLUSH && IFETCH;
    wire        ifeed = (!jump || rl) && (!IFETCH || qn >= {2'b00, woff} + 5'd6);
    assign ce = ph && (rst || (ifeed && (!req || op_done)));

    // ------------------------------------------------------------------ the machine
    integer i;
    reg [7:0]  nq [0:15];
    reg [4:0]  nqn;
    reg [19:0] nqbase;
    reg        busy;
    always @(posedge clk) begin
        ph <= ~ph;                              // (CE keeps pulsing in reset: the core samples RST)
        if (rst) begin
            qn <= 5'd0; qbase <= 20'hFFFF0; fresh <= 1'b1; rl <= 1'b0;
            op_busy <= 1'b0; op_done <= 1'b0; got <= 1'b0;
            bus_req <= 1'b0; bus_we <= 1'b0; bus_io <= 1'b0; bus_inta <= 1'b0; bus_second <= 1'b0;
            bus_wide <= 1'b0;
            din <= 16'h0000;
        end else begin
            // ---- fast: the bus handshake
            if (bus_req && bus_ack) begin
                bus_req  <= 1'b0;
                got      <= 1'b1;
                got_data <= bus_rdata;
                got_hi   <= bus_rdata_hi;
            end

            // ---- slow
            if (ph) begin
                dbg_ia <= IADDR[19:0];

                // the queue: append a fetched byte (decided from registered state only), then
                // consume for the core's step, or restart at a jump target
                for (i = 0; i < 16; i = i + 1) nq[i] = q[i];
                nqn = qn;
                if (got && !cyc_op && f_addr == qbase + {15'd0, qn} && qn != 5'd16) begin
                    nq[qn] = got_data;                          // (a stale fetch doesn't match)
                    nqn    = qn + 5'd1;
                    if (f_wide && qn != 5'd15) begin
                        nq[qn + 5'd1] = got_hi;
                        nqn = qn + 5'd2;
                    end
                end
                if (jump && !rl && !ce) begin                   // a jump: restart at the target
                    qbase <= IADDR[19:0];
                    qn    <= 5'd0;
                    fresh <= 1'b1;
                    rl    <= 1'b1;
                end else if (ce && IFETCH && !fresh) begin      // executed ISIZE bytes
                    for (i = 0; i < 16; i = i + 1)
                        q[i] <= (i + ISIZE < 16) ? nq[i + ISIZE] : 8'h00;
                    qn    <= nqn - {2'b00, ISIZE};
                    qbase <= qbase + {17'd0, ISIZE};
                end else begin
                    for (i = 0; i < 16; i = i + 1) q[i] <= nq[i];
                    qn <= nqn;
                end
                if (ce) begin
                    rl <= 1'b0;
                    if (IFETCH) fresh <= 1'b0;                  // the new stream's first is loaded
                end
                // where the next prefetch goes: consuming doesn't move qbase + qn
                nqbase = qbase + {15'd0, nqn};

                // the step's data access: its byte(s) arrive, it completes with CE, it starts
                if (got && cyc_op) begin
                    if (op_wide) begin
                        din <= {got_hi, got_data}; op_done <= 1'b1; op_busy <= 1'b0;
                    end else if (op_inta) begin
                        if (!op_k) op_k <= 1'b1;
                        else begin din <= {8'h00, got_data}; op_done <= 1'b1; op_busy <= 1'b0; end
                    end else if (!op_k) begin
                        din[7:0] <= got_data;
                        if (op_word) op_k <= 1'b1;
                        else begin din[15:8] <= 8'h00; op_done <= 1'b1; op_busy <= 1'b0; end
                    end else begin
                        din[15:8] <= got_data; op_done <= 1'b1; op_busy <= 1'b0;
                    end
                end
                if (ce && req) begin
                    op_busy <= 1'b0; op_done <= 1'b0;
                end else if (req && !op_busy && !op_done) begin
                    op_busy  <= 1'b1;
                    op_inta  <= INTA;
                    op_io    <= IORQ & !INTA;
                    op_wr    <= WR & !INTA;
                    op_word  <= WORD & !INTA;
                    op_wide  <= WORD & !INTA & !IORQ & !ADDR[0];
                    op_addr  <= IORQ ? {4'd0, ADDR[15:0]} : ADDR[19:0];
                    op_wdata <= DOUT;
                    op_k     <= 1'b0;
                end

                // the next bus cycle: the data access first, else prefetch (one at a time)
                busy = bus_req && !bus_ack;
                if (got) got <= 1'b0;
                if (!busy && !(bus_req && bus_ack)) begin
                    if (op_busy && !op_done &&
                        !(got && cyc_op && (op_inta ? op_k : (op_wide || !op_word || op_k)))) begin
                        // (the op's next byte: op_k as it will be after this edge)
                        bus_req    <= 1'b1;
                        cyc_op     <= 1'b1;
                        bus_inta   <= op_inta;
                        bus_second <= op_inta && (op_k || (got && cyc_op));
                        bus_io     <= op_io;
                        bus_we     <= op_wr;
                        bus_addr   <= op_io ? {4'd0, op_addr[15:0] + {15'd0, op_k || (got && cyc_op)}}
                                            : op_addr + {19'd0, op_k || (got && cyc_op)};
                        bus_wdata  <= (op_k || (got && cyc_op)) ? op_wdata[15:8] : op_wdata[7:0];
                        bus_wdata_hi <= op_wdata[15:8];
                        bus_wide   <= op_wide;
                    end else if (nqn != 5'd16 && !(jump && !rl)) begin
                        bus_req    <= 1'b1;
                        cyc_op     <= 1'b0;
                        bus_inta   <= 1'b0; bus_second <= 1'b0; bus_io <= 1'b0; bus_we <= 1'b0;
                        bus_addr   <= nqbase;
                        f_addr     <= nqbase;
                        bus_wide   <= !nqbase[0] && nqn <= 5'd14;      // a word when it fits
                        f_wide     <= !nqbase[0] && nqn <= 5'd14;
                    end
                end
            end
        end
    end

`ifdef N186_TRACE
    always @(posedge clk) if (ce && !rst && IADDR[19:8] == 12'h005)
        $display("n186 IADDR %05h IF %b IS %0d FL %b | qbase %05h qn %0d fresh %b | INSTR %012h | req m%b i%b a%b w%b W%b ADDR %05h DOUT %04h DIN %04h",
                 IADDR[19:0], IFETCH, ISIZE, FLUSH, qbase, qn, fresh, INSTR, MREQ, IORQ, INTA, WR, WORD, ADDR[19:0], DOUT, din);
`endif
endmodule
