// SD card DMA: moves one 512-byte data block between the SD card's SPI bus and memory, so the
// CPU only sends the commands (CMD17/CMD24, the data token) and the CRC.
//
// CPU ports (onechip devices, 2C8h-2CBh):
//   2C8h  memory address bits 7:0      2C9h  bits 15:8      2CAh  bits 19:16 (a physical address)
//   2CBh  write 1: read a block from the card into memory (sends FFh, stores what comes back)
//         write 2: write a block from memory to the card
//         read:    bit 0 busy
// The address advances as it goes, so after a block it points just past it.
//
// While busy it drives the SPI master (spi_*; the SoC muxes it in place of the CPU's SPI port)
// and memory through its own arbiter port (m_*, word address, one byte lane per access; its
// writes invalidate the CPU cache's lines like the host's). One byte at a time: about 45
// clocks a byte at the fast SPI clock, against ~200 for the CPU's loop.
module sd_dma (
    input  wire        clk,
    input  wire        rst,

    input  wire        wr,                  // a CPU write to 2C8h-2CBh (a = low 2 bits)
    input  wire [1:0]  a,
    input  wire [7:0]  din,
    output wire        busy,

    output reg         spi_start,
    output reg  [7:0]  spi_tx,
    input  wire        spi_done,
    input  wire [7:0]  spi_rx,

    output reg         m_req,
    output reg         m_we,
    output reg  [23:0] m_addr,
    output reg  [15:0] m_wdata,
    output reg  [1:0]  m_be,
    input  wire        m_ack,
    input  wire [15:0] m_rdata
);
    localparam S_IDLE = 3'd0, S_SPI = 3'd1, S_SWAIT = 3'd2, S_MEM = 3'd3, S_MWAIT = 3'd4;
    reg  [2:0]  st;
    reg         dir_wr;                     // 1: memory -> card
    reg  [19:0] addr;
    reg  [9:0]  left;
    reg  [7:0]  byte_;
    assign busy = (st != S_IDLE);

    always @(posedge clk) begin
        spi_start <= 1'b0;
        if (rst) begin
            st <= S_IDLE; m_req <= 1'b0; addr <= 20'd0;
        end else case (st)
            S_IDLE:
                if (wr) case (a)
                    2'd0: addr[7:0]   <= din;
                    2'd1: addr[15:8]  <= din;
                    2'd2: addr[19:16] <= din[3:0];
                    default:
                        if (din[1:0] == 2'd1 || din[1:0] == 2'd2) begin
                            dir_wr <= din[1];
                            left   <= 10'd512;
                            st     <= din[1] ? S_MEM : S_SPI;
                        end
                endcase
            // card -> memory: clock a byte in, store it
            // memory -> card: fetch a byte, clock it out
            S_SPI: begin
                spi_tx    <= dir_wr ? byte_ : 8'hFF;
                spi_start <= 1'b1;
                st        <= S_SWAIT;
            end
            S_SWAIT:
                if (spi_done) begin
                    if (dir_wr) begin
                        addr <= addr + 20'd1;
                        left <= left - 10'd1;
                        st   <= (left == 10'd1) ? S_IDLE : S_MEM;
                    end else begin
                        byte_ <= spi_rx;
                        st    <= S_MEM;
                    end
                end
            S_MEM: begin
                m_req   <= 1'b1;
                m_we    <= !dir_wr;
                m_addr  <= {5'd0, addr[19:1]};
                m_wdata <= {byte_, byte_};
                m_be    <= addr[0] ? 2'b10 : 2'b01;
                st      <= S_MWAIT;
            end
            S_MWAIT:
                if (m_ack) begin
                    m_req <= 1'b0;
                    if (dir_wr) begin
                        byte_ <= addr[0] ? m_rdata[15:8] : m_rdata[7:0];
                        st    <= S_SPI;
                    end else begin
                        addr <= addr + 20'd1;
                        left <= left - 10'd1;
                        st   <= (left == 10'd1) ? S_IDLE : S_SPI;
                    end
                end
            default: st <= S_IDLE;
        endcase
    end
endmodule
