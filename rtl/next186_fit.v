// Next186 fit test: the CPU core alone (Next186_CPU + ALU + registers, rtl/ext/next186, fetched by
// tools/fetch_next186.sh), to get LE, M4K and Fmax numbers on the EP1C12 before designing a BIU.
//
// As in mcl86_fit, the CPU's pins are internal: inputs come from an LFSR (so synthesis can't treat
// them as constant) and every output is XOR-folded into one register on LED1. Clocked like the
// SoC (MULT 2: 42.95 MHz); the timing report's slack gives the core's Fmax.
module next186_fit #(
    parameter MULT = 2
) (
    input  wire clk_21m,                    // PIN_28
    output reg  led0                        // PIN_43
);
    wire clk, pll_locked;
    sys_pll #(.MULT(MULT)) pll (.inclk0 (clk_21m), .c0 (clk), .locked (pll_locked));
    reg [1:0] rst_pipe;
    always @(posedge clk) rst_pipe <= {rst_pipe[0], ~pll_locked};
    wire rst = rst_pipe[1];

    reg [63:0] lfsr = 64'h1;
    always @(posedge clk)
        lfsr <= {lfsr[62:0], lfsr[63] ^ lfsr[62] ^ lfsr[60] ^ lfsr[59]};
    reg [47:0] instr;                       // registered, as a real instruction queue would be
    reg [15:0] din;
    always @(posedge clk) begin
        instr <= {lfsr[47:0]};
        din   <= lfsr[63:48];
    end

    wire [20:0] addr, iaddr;
    wire [15:0] dout;
    wire        mreq, iorq, inta, wr, word, lock, ifetch, flush, halt;
    wire [2:0]  isize;
    Next186_CPU cpu (
        .ADDR (addr), .DIN (din), .DOUT (dout), .CLK (clk), .CE (lfsr[5] | lfsr[9]),
        .INTR (lfsr[13] & lfsr[17]), .NMI (1'b0), .RST (rst),
        .MREQ (mreq), .IORQ (iorq), .INTA (inta), .WR (wr), .WORD (word), .LOCK (lock),
        .IADDR (iaddr), .INSTR (instr), .IFETCH (ifetch), .FLUSH (flush), .ISIZE (isize),
        .HALT (halt)
    );
    always @(posedge clk)
        led0 <= ^{addr, iaddr, dout, mreq, iorq, inta, wr, word, lock, ifetch, flush, isize, halt};
endmodule
