// 8259A programmable interrupt controller: the subset an IBM PC/XT BIOS and ELKS use.
//
// Single PIC (no cascade), 8086 mode. Supported:
//   - ICW1 (bit 3 LTIM: level mode; bit 1 SNGL is assumed; ICW4 is read if requested)
//   - ICW2: vector base (bits 7:3)
//   - ICW3 and ICW4: accepted and ignored except AEOI (ICW4 bit 1)
//   - OCW1: mask (read back on an odd-address read)
//   - OCW2: non-specific EOI, specific EOI (rotation commands: treated as their EOI part)
//   - OCW3: read IRR or ISR on the next even-address read; poll mode is not supported
// Priority is fixed, IR0 highest. Inputs are edge-triggered unless ICW1 set LTIM: a rising
// edge sets the IRR bit, which stays set (edge mode) until acknowledged.
//
// CPU side: synchronous register access (rd/wr strobes, one cycle) plus the two INTA cycles
// from cpu86 (inta_first = first, inta_vec = second, which returns the vector).
module pic8259 (
    input  wire       clk,
    input  wire       rst,

    input  wire       cs,               // port 20h/21h selected
    input  wire       a0,
    input  wire       wr,
    input  wire       rd,
    input  wire [7:0] din,
    output reg  [7:0] dout,

    input  wire       inta_first,       // first INTA cycle (pulse)
    input  wire       inta_second,      // second INTA cycle (pulse); vector on dout_vec
    output wire [7:0] vector,

    input  wire [7:0] ir,               // interrupt request lines
    output wire       intr
);
    reg [7:0] irr, isr, imr;
    reg [4:0] base;                     // ICW2[7:3]
    reg       ltim, aeoi, need_icw4;
    reg [1:0] icw_step;                 // 0 = initialized, 1 = expect ICW2, 2 = ICW3, 3 = ICW4
    reg       read_isr;
    reg [7:0] ir_d;
    reg [2:0] ack_level;                // level frozen at the first INTA

    // Highest-priority pending request that isn't masked, compared against the highest
    // in-service level (fixed priority: lower number wins).
    function [3:0] highest;             // {found, level}
        input [7:0] v;
        casez (v)
            8'b???????1: highest = 4'b1000;
            8'b??????10: highest = 4'b1001;
            8'b?????100: highest = 4'b1010;
            8'b????1000: highest = 4'b1011;
            8'b???10000: highest = 4'b1100;
            8'b??100000: highest = 4'b1101;
            8'b?1000000: highest = 4'b1110;
            8'b10000000: highest = 4'b1111;
            default:     highest = 4'b0000;
        endcase
    endfunction

    wire [3:0] req = highest(irr & ~imr);
    wire [3:0] svc = highest(isr);
    assign intr   = (icw_step == 2'd0) && req[3] && (!svc[3] || req[2:0] < svc[2:0]);
    assign vector = {base, ack_level};

    wire [7:0] rise = ir & ~ir_d;

    always @(posedge clk) begin
        if (rst) begin
            irr <= 8'h00; isr <= 8'h00; imr <= 8'hFF;
            base <= 5'h01;              // vectors 08h-0Fh until the BIOS says otherwise
            ltim <= 1'b0; aeoi <= 1'b0; need_icw4 <= 1'b0;
            icw_step <= 2'd0; read_isr <= 1'b0; ir_d <= 8'h00; ack_level <= 3'd0;
        end else begin
            ir_d <= ir;
            // Requests
            if (ltim)
                irr <= (irr & ir) | ir;
            else
                irr <= irr | rise;

            // INTA: freeze the level, move it from IRR to ISR, hand out the vector
            if (inta_first) begin
                ack_level <= req[3] ? req[2:0] : 3'd7;          // spurious: IR7
            end
            if (inta_second) begin
                irr[ack_level] <= 1'b0;
                if (!aeoi)
                    isr[ack_level] <= 1'b1;
            end

            if (cs && wr) begin
                if (!a0 && din[4]) begin                        // ICW1
                    ltim      <= din[3];
                    need_icw4 <= din[0];
                    icw_step  <= 2'd1;
                    imr       <= 8'h00;
                    isr       <= 8'h00;
                    irr       <= 8'h00;
                    read_isr  <= 1'b0;
                    aeoi      <= 1'b0;
                end else if (a0 && icw_step == 2'd1) begin      // ICW2
                    base     <= din[7:3];
                    icw_step <= need_icw4 ? 2'd3 : 2'd0;        // single PIC: no ICW3
                end else if (a0 && icw_step == 2'd3) begin      // ICW4
                    aeoi     <= din[1];
                    icw_step <= 2'd0;
                end else if (a0) begin                          // OCW1
                    imr <= din;
                end else if (!din[3]) begin                     // OCW2
                    if (din[5]) begin                           // EOI
                        if (din[6])
                            isr[din[2:0]] <= 1'b0;              // specific
                        else if (svc[3])
                            isr[svc[2:0]] <= 1'b0;              // non-specific
                    end
                end else begin                                  // OCW3
                    if (din[1])
                        read_isr <= din[0];
                end
            end
        end
    end

    always @* begin
        if (a0)
            dout = imr;
        else
            dout = read_isr ? isr : irr;
    end
endmodule
