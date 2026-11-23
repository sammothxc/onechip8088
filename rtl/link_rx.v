// Link receiver: SLIP-decodes bytes from the UART into a frame buffer and checks the CRC.
// The format is in docs/link-protocol.md.
//
// Bytes go to the buffer as they arrive (buf_we/buf_waddr/buf_wdata). On END, a frame with at
// least MIN_LEN bytes and a good CRC raises frame_ok for one cycle, with frame_len counting the 2
// CRC bytes. The consumer then owns the buffer until it drops busy. Any byte that arrives while busy
// spoils the frame it belongs to (the host waits for each response, so this is only a guard).
// Bad frames pulse frame_bad.
//
// Alongside, every decoded byte goes out on dec_* whether or not the buffer takes it (busy, or
// longer than the buffer), with dec_first on a frame's first byte; fend pulses at each frame's
// END with fend_good = its CRC checked. Link channel 2 (Ethernet, up to 1.5 KB) uses this stream
// directly, so it needs neither the buffer nor the bridge.
module link_rx #(
    parameter AW      = 9,              // buffer: 2**AW bytes
    parameter MIN_LEN = 5               // chan, op, tag + CRC
) (
    input  wire          clk,
    input  wire          rst,
    input  wire          in_valid,
    input  wire [7:0]    in_data,
    input  wire          busy,

    output reg           buf_we,
    output reg  [AW-1:0] buf_waddr,
    output reg  [7:0]    buf_wdata,

    output reg           frame_ok,
    output reg           frame_bad,
    output reg  [AW:0]   frame_len,

    output reg           dec_valid,
    output reg           dec_first,
    output reg  [7:0]    dec_data,
    output reg           fend,
    output reg           fend_good
);
    localparam [7:0] SLIP_END     = 8'hC0;
    localparam [7:0] SLIP_ESC     = 8'hDB;
    localparam [7:0] SLIP_ESC_END = 8'hDC;
    localparam [7:0] SLIP_ESC_ESC = 8'hDD;

    reg [AW:0]  len;
    reg [15:0]  crc;
    reg         esc;
    reg         spoiled;

    wire [7:0]  dec = !esc              ? in_data :
                      (in_data == SLIP_ESC_END) ? SLIP_END :
                      (in_data == SLIP_ESC_ESC) ? SLIP_ESC : in_data;
    wire [15:0] crc_next;

    crc16_byte crc_u (.crc_in(crc), .d(dec), .crc_out(crc_next));

    reg  [15:0] crc2;                   // the CRC of every byte, for the dec_* stream
    reg         got;                    // a byte since the last END
    wire [15:0] crc2_next;
    crc16_byte crc_u2 (.crc_in(crc2), .d(dec), .crc_out(crc2_next));
    always @(posedge clk) begin
        dec_valid <= 1'b0;
        fend      <= 1'b0;
        if (rst) begin
            crc2 <= 16'hFFFF; got <= 1'b0;
        end else if (in_valid) begin
            if (in_data == SLIP_END) begin
                fend      <= got;
                fend_good <= (crc2 == 16'h0000);
                crc2      <= 16'hFFFF;
                got       <= 1'b0;
            end else if (!(in_data == SLIP_ESC && !esc)) begin
                dec_valid <= 1'b1;
                dec_first <= !got;
                dec_data  <= dec;
                crc2      <= crc2_next;
                got       <= 1'b1;
            end
        end
    end

    always @(posedge clk) begin
        buf_we    <= 1'b0;
        frame_ok  <= 1'b0;
        frame_bad <= 1'b0;
        if (rst) begin
            len     <= {(AW+1){1'b0}};
            crc     <= 16'hFFFF;
            esc     <= 1'b0;
            spoiled <= 1'b0;
        end else if (in_valid) begin
            if (in_data == SLIP_END) begin
                if (len != 0) begin
                    if (!spoiled && !busy && len >= MIN_LEN && crc == 16'h0000) begin
                        frame_ok  <= 1'b1;
                        frame_len <= len;
                    end else
                        frame_bad <= 1'b1;
                end
                len     <= {(AW+1){1'b0}};
                crc     <= 16'hFFFF;
                esc     <= 1'b0;
                spoiled <= 1'b0;
            end else if (in_data == SLIP_ESC && !esc) begin
                esc <= 1'b1;
            end else begin
                esc <= 1'b0;
                if (busy || len[AW])
                    spoiled <= 1'b1;            // buffer in use, or frame too long
                else begin
                    buf_we    <= 1'b1;
                    buf_waddr <= len[AW-1:0];
                    buf_wdata <= dec;
                    len       <= len + 1'b1;
                    crc       <= crc_next;
                end
            end
        end
    end
endmodule
