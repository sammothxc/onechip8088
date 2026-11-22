// CRC-16/CCITT-FALSE, one byte per call: poly 0x1021, init 0xFFFF, MSB first, no final XOR.
// Appending the CRC big-endian makes the CRC of the whole frame 0, which is how link_rx checks it.
module crc16_byte (
    input  wire [15:0] crc_in,
    input  wire [7:0]  d,
    output reg  [15:0] crc_out
);
    integer i;
    always @* begin
        crc_out = crc_in;
        for (i = 7; i >= 0; i = i - 1)
            crc_out = {crc_out[14:0], 1'b0} ^ ((crc_out[15] ^ d[i]) ? 16'h1021 : 16'h0000);
    end
endmodule
