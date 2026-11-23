// (The M1 probe's renderer, with on-chip VRAM; the SoC uses cga_text.v.)
// CGA-style 80x25 text renderer on the 1024x768 LCD: 8x16 cells (CP437 font), 640x400 centred
// (192 px left and right, 184 px top and bottom), black border.
//
// Runs entirely on the pixel clock. The register inputs (start, cursor, shape, control) come from
// the system clock and are quasi-static. They are synchronized here and may tear for a frame when
// they change, which is invisible at 60 Hz.
//
// Attributes follow CGA:
//   - bits 3:0: foreground;
//   - bits 6:4: background;
//   - bit 7: blink when ctrl_blink is set, otherwise the background's intensity bit.
// The 16 colors are the standard CGA RGBI palette (with brown) on the 6-6-6 DAC.
//
// Pipeline (pixel clocks after timing's registered outputs):
//   A: cell address and cell-relative x/y        B: VRAM read
//   C: font ROM read, attribute latched           D: pixel -> colour -> RGB registers
// hsync/vsync go through the same four stages so they stay aligned with the colour.
`ifndef FONT_HEX
`define FONT_HEX "../../rtl/video/font_cp437.hex"
`endif

module cga_text_vram (
    input  wire        pclk,
    input  wire        prst,                // pixel-domain reset, active high

    input  wire [10:0] reg_start,           // first cell shown (CRTC R12/R13), in cells
    input  wire [10:0] reg_cursor,          // cursor cell (CRTC R14/R15)
    input  wire [4:0]  reg_cur_start,       // first cursor scanline (0-15); bit 4 = cursor off
    input  wire [3:0]  reg_cur_end,         // last cursor scanline
    input  wire        reg_blink,           // attribute bit 7 = blink (1) or bright background (0)
    input  wire        reg_enable,          // 0: blank the text area

    output wire [10:0] vram_addr,
    input  wire [15:0] vram_data,           // one pixel clock after vram_addr

    output reg  [5:0]  r,
    output reg  [5:0]  g,
    output reg  [5:0]  b,
    output reg         hsync,
    output reg         vsync,

    output reg         st_vblank,           // for CGA status port 3DAh (pixel clock domain):
    output reg         st_blank             //   vertical blank; outside the 640x400 text area
);
    localparam X0 = 192, Y0 = 184, W = 640, H = 400;

    // ---- register inputs into this clock domain
    reg [10:0] s_start0,  s_start;
    reg [10:0] s_cursor0, s_cursor;
    reg [4:0]  s_cs0,     s_cs;
    reg [3:0]  s_ce0,     s_ce;
    reg [1:0]  s_ctl0,    s_ctl;
    always @(posedge pclk) begin
        s_start0  <= reg_start;     s_start  <= s_start0;
        s_cursor0 <= reg_cursor;    s_cursor <= s_cursor0;
        s_cs0     <= reg_cur_start; s_cs     <= s_cs0;
        s_ce0     <= reg_cur_end;   s_ce     <= s_ce0;
        s_ctl0    <= {reg_enable, reg_blink};
        s_ctl     <= s_ctl0;
    end

    // ---- timing
    wire        t_hs, t_vs, t_vis;
    wire [10:0] t_x;
    wire [9:0]  t_y;

    timing tim (
        .pixel_clk (pclk),
        .rst_n     (~prst),
        .hsync     (t_hs),
        .vsync     (t_vs),
        .visible   (t_vis),
        .pixel_x   (t_x),
        .pixel_y   (t_y)
    );

    // Blink phases from a frame counter: cursor ~3.7 Hz, attribute blink ~1.9 Hz (CGA-like).
    reg [5:0] frame;
    reg       t_vs_d;
    always @(posedge pclk) begin
        t_vs_d <= t_vs;
        if (prst)
            frame <= 6'd0;
        else if (t_vs_d && !t_vs)           // start of vsync (active low)
            frame <= frame + 6'd1;
    end
    wire cur_phase   = frame[3];
    wire blink_phase = frame[4];

    // ---- CGA status: "display enable inactive" is approximated by being outside the text area,
    // the window where a real CGA lets software touch VRAM without snow.
    always @(posedge pclk) begin
        st_vblank <= (t_y >= Y0 + H);
        st_blank  <= !((t_x >= X0) && (t_x < X0 + W) && (t_y >= Y0) && (t_y < Y0 + H));
    end

    // ---- stage A
    wire [10:0] dx = t_x - X0;
    wire [9:0]  dy = t_y - Y0;
    wire        in_area = (t_x >= X0) && (t_x < X0 + W) && (t_y >= Y0) && (t_y < Y0 + H);
    wire [6:0]  col = dx[9:3];
    wire [4:0]  row = dy[8:4];
    wire [10:0] row80 = {row, 6'b0} + {2'b0, row, 4'b0};    // row * 80

    reg [10:0] a_cell;
    reg [2:0]  a_xb;
    reg [3:0]  a_yl;
    reg        a_in, a_hs, a_vs;
    always @(posedge pclk) begin
        a_cell <= s_start + row80 + {4'b0, col};
        a_xb   <= dx[2:0];
        a_yl   <= dy[3:0];
        a_in   <= in_area && s_ctl[1];
        a_hs   <= t_hs;
        a_vs   <= t_vs;
    end
    assign vram_addr = a_cell;

    // ---- stage B: VRAM read
    reg [2:0]  b_xb;
    reg [3:0]  b_yl;
    reg        b_in, b_hs, b_vs, b_cur;
    always @(posedge pclk) begin
        b_xb  <= a_xb;
        b_yl  <= a_yl;
        b_in  <= a_in;
        b_hs  <= a_hs;
        b_vs  <= a_vs;
        b_cur <= (a_cell == s_cursor);
    end

    // ---- stage C: font ROM read (address = {char, scanline})
    reg [7:0] font [0:4095];
    initial $readmemh(`FONT_HEX, font);

    reg [7:0]  c_bits;
    reg [7:0]  c_attr;
    reg [2:0]  c_xb;
    reg        c_in, c_hs, c_vs, c_cur;
    always @(posedge pclk) begin
        c_bits <= font[{vram_data[7:0], b_yl}];
        c_attr <= vram_data[15:8];
        c_xb   <= b_xb;
        c_in   <= b_in;
        c_hs   <= b_hs;
        c_vs   <= b_vs;
        c_cur  <= b_cur && !s_cs[4] && cur_phase && (b_yl >= s_cs[3:0]) && (b_yl <= s_ce);
    end

    // ---- stage D: colour
    function [17:0] cga_rgb;                // {r, g, b}, 6 bits each
        input [3:0] i;
        case (i)
            4'h0: cga_rgb = {6'h00, 6'h00, 6'h00};
            4'h1: cga_rgb = {6'h00, 6'h00, 6'h2A};
            4'h2: cga_rgb = {6'h00, 6'h2A, 6'h00};
            4'h3: cga_rgb = {6'h00, 6'h2A, 6'h2A};
            4'h4: cga_rgb = {6'h2A, 6'h00, 6'h00};
            4'h5: cga_rgb = {6'h2A, 6'h00, 6'h2A};
            4'h6: cga_rgb = {6'h2A, 6'h15, 6'h00};  // brown
            4'h7: cga_rgb = {6'h2A, 6'h2A, 6'h2A};
            4'h8: cga_rgb = {6'h15, 6'h15, 6'h15};
            4'h9: cga_rgb = {6'h15, 6'h15, 6'h3F};
            4'hA: cga_rgb = {6'h15, 6'h3F, 6'h15};
            4'hB: cga_rgb = {6'h15, 6'h3F, 6'h3F};
            4'hC: cga_rgb = {6'h3F, 6'h15, 6'h15};
            4'hD: cga_rgb = {6'h3F, 6'h15, 6'h3F};
            4'hE: cga_rgb = {6'h3F, 6'h3F, 6'h15};
            default: cga_rgb = {6'h3F, 6'h3F, 6'h3F};
        endcase
    endfunction

    wire       blinking = s_ctl[0] && c_attr[7];
    wire [3:0] bg       = s_ctl[0] ? {1'b0, c_attr[6:4]} : c_attr[7:4];
    wire [3:0] fg       = c_attr[3:0];
    wire       fg_on    = (c_bits[3'd7 - c_xb] && !(blinking && !blink_phase)) || c_cur;
    wire [17:0] rgb     = !c_in ? 18'd0 : cga_rgb(fg_on ? fg : bg);

    always @(posedge pclk) begin
        r     <= rgb[17:12];
        g     <= rgb[11:6];
        b     <= rgb[5:0];
        hsync <= c_hs;
        vsync <= c_vs;
    end
endmodule
