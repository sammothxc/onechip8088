// Link-disk mailbox at 2B0h-2BFh: the option ROM (fw/linkdisk.asm) posts a sector request,
// something outside the PC serves it by writing or reading PC memory directly (the testbench
// in simulation, the host through the debug bridge on hardware), then marks it done.
//
//   2B0  command (write): 02h read sectors, 03h write sectors. Sets busy.
//   2B1  status (read): bit 0 busy, bit 7 error (set by the server)
//   2B2-2B5  LBA, little-endian       2B6  sector count (1-128)
//   2B8-2BA  buffer physical address (20 bits), little-endian
//   2BE  'O' and 2BF 'C' (read): presence check for the ROM
//
// Server side: req is high while busy. The server reads cmd/lba/count/addr, moves the data,
// then pulses done (with err if it failed).
module linkdisk (
    input  wire        clk,
    input  wire        rst,

    input  wire        cs,
    input  wire [3:0]  a,
    input  wire        wr,
    input  wire [7:0]  din,
    output reg  [7:0]  dout,

    output wire        req,
    output reg  [7:0]  cmd,
    output reg  [31:0] lba,
    output reg  [7:0]  count,
    output reg  [19:0] addr,
    input  wire        done,
    input  wire        err
);
    reg busy, error;
    assign req = busy;

    always @(posedge clk) begin
        if (rst) begin
            busy <= 1'b0; error <= 1'b0; cmd <= 8'h00; lba <= 32'd0; count <= 8'd0;
            addr <= 20'd0;
        end else begin
            if (cs && wr) case (a)
                4'h0: begin cmd <= din; busy <= 1'b1; error <= 1'b0; end
                4'h2: lba[7:0]    <= din;
                4'h3: lba[15:8]   <= din;
                4'h4: lba[23:16]  <= din;
                4'h5: lba[31:24]  <= din;
                4'h6: count       <= din;
                4'h8: addr[7:0]   <= din;
                4'h9: addr[15:8]  <= din;
                4'hA: addr[19:16] <= din[3:0];
                default: ;
            endcase
            if (done) begin
                busy  <= 1'b0;
                error <= err;
            end
        end
    end

    always @* begin
        case (a)
            4'h0: dout = cmd;
            4'h1: dout = {error, 6'd0, busy};
            4'h2: dout = lba[7:0];
            4'h3: dout = lba[15:8];
            4'h4: dout = lba[23:16];
            4'h5: dout = lba[31:24];
            4'h6: dout = count;
            4'h8: dout = addr[7:0];
            4'h9: dout = addr[15:8];
            4'hA: dout = {4'd0, addr[19:16]};
            4'hE: dout = "O";
            4'hF: dout = "C";
            default: dout = 8'hFF;
        endcase
    end
endmodule
