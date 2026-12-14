// CGA-style renderer on the 1024x768 LCD. Text: 8x16 cells (CP437 font), in one of two layouts:
//   reg_wide = 0: 80x25, 640x400 centred (192 px left and right, 184 px top and bottom)
//   reg_wide = 1: 128x48, the whole panel
//   reg_wide = 0 and reg_stretch = 1: 80x25 in 12x30 cells, 960x750 at (32, 9): the 8x16 font
//     scaled by nearest neighbour (font columns 2,1,2,1,.. pixels wide; rows 7 and 15 single
//     height, the rest doubled)
// Graphics (reg_gfx, CGA 640x200 at 1 bpp, BIOS mode 6) uses the 80x25 grid: each text cell is
// one byte of 8 pixels across and 8 graphics lines down, graphics line = row * 8 + font row / 2.
// So 640x200 is line-doubled to 640x400, or stretched with the text to 960x750 (reg_stretch).
// Pixels are reg_fg on black; reg_wide is ignored.
//
// Cells come from a 256-word line buffer: two halves of 128 words, for even and odd text rows.
// The buffer is filled on the system clock (lb_*) by a fetcher that copies rows out of SDRAM.
// This module asks for them: fr_tgl toggles with fr_row = the row wanted, once in vertical
// blanking for row 0, and at the start of each row r for row r + 1, so a row has a whole
// 16-line row time (331 us) to arrive in the half that isn't on screen.
// In graphics the unit is a pair of graphics lines (0-99): 40 words of the even line (B8000
// bank) at half offset 0, 40 of the odd line (BA000 bank) at offset 64. A pair is 4 LCD lines
// (83 us), or 7-8 when stretched.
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
//   A: cell address and cell-relative x/y        B: line buffer read
//   C: font ROM read, attribute latched           D: pixel -> colour -> RGB registers
// hsync/vsync go through the same four stages so they stay aligned with the colour.
`ifndef FONT_HEX
`define FONT_HEX "../../rtl/video/font_cp437.hex"
`endif

module cga_text (
    input  wire        pclk,
    input  wire        prst,                // pixel-domain reset, active high

    input  wire [13:0] reg_start,           // first cell shown (CRTC R12/R13), in cells
    input  wire [13:0] reg_cursor,          // cursor cell (CRTC R14/R15)
    input  wire        reg_wide,            // 128x48 full-panel layout
    input  wire        reg_stretch,         // 80x25 stretched to 960x750 (when not wide)
    input  wire [4:0]  reg_cur_start,       // first cursor scanline (0-15); bit 4 = cursor off
    input  wire [3:0]  reg_cur_end,         // last cursor scanline
    input  wire        reg_blink,           // attribute bit 7 = blink (1) or bright background (0)
    input  wire        reg_enable,          // 0: blank the text area
    input  wire        reg_gfx,             // 640x200 graphics
    input  wire [3:0]  reg_fg,              // graphics foreground colour

    input  wire        lb_wclk,             // line buffer write port (system clock)
    input  wire        lb_we,
    input  wire [7:0]  lb_waddr,            // {row[0], column}
    input  wire [15:0] lb_wdata,            // {attribute, character}
    output reg         fr_tgl,              // row fetch request (pixel clock; fr_row is held
    output reg  [6:0]  fr_row,              // until the next request, >= 4 lines later):
                                            //   text row, or graphics line pair

    output reg  [5:0]  r,
    output reg  [5:0]  g,
    output reg  [5:0]  b,
    output reg         hsync,
    output reg         vsync,

    output reg         st_vblank,           // for CGA status port 3DAh (pixel clock domain):
    output reg         st_blank             //   vertical blank; outside the 640x400 text area
);

    // ---- register inputs into this clock domain
    reg [13:0] s_start0,  s_start;
    reg [13:0] s_cursor0, s_cursor;
    reg        s_wide0,   s_wide;
    reg        s_str0,    s_str;
    reg [4:0]  s_cs0,     s_cs;
    reg [3:0]  s_ce0,     s_ce;
    reg [1:0]  s_ctl0,    s_ctl;
    reg        s_gfx0,    s_gfx;
    reg [3:0]  s_fg0,     s_fg;
    always @(posedge pclk) begin
        s_start0  <= reg_start;     s_start  <= s_start0;
        s_cursor0 <= reg_cursor;    s_cursor <= s_cursor0;
        s_wide0   <= reg_wide && !reg_gfx;
        s_wide    <= s_wide0;
        s_str0    <= reg_stretch && !(reg_wide && !reg_gfx);
        s_gfx0    <= reg_gfx;       s_gfx    <= s_gfx0;
        s_fg0     <= reg_fg;        s_fg     <= s_fg0;
        s_str     <= s_str0;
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

    // ---- layout
    wire [10:0] X0   = s_wide ? 11'd0    : s_str ? 11'd32  : 11'd192;
    wire [9:0]  Y0   = s_wide ? 10'd0    : s_str ? 10'd9   : 10'd184;
    wire [10:0] W    = s_wide ? 11'd1024 : s_str ? 11'd960 : 11'd640;
    wire [9:0]  H    = s_wide ? 10'd768  : s_str ? 10'd750 : 10'd400;
    wire [5:0]  ROWS = s_wide ? 6'd48    : 6'd25;

    // stretched cells: counters across (0-11 per cell) and down (0-29 per row). The horizontal
    // one restarts as t_x enters the area; the vertical one steps at the start of each line
    // (t_x == 0), so it is valid from t_x == 1 on.
    reg [3:0] hsub;  reg [6:0] hcol;
    reg [4:0] vsub;  reg [5:0] vrow;
    always @(posedge pclk) begin
        if (t_x == X0 - 11'd1) begin
            hsub <= 4'd0; hcol <= 7'd0;
        end else if (hsub == 4'd11) begin
            hsub <= 4'd0; hcol <= hcol + 7'd1;
        end else
            hsub <= hsub + 4'd1;
        if (t_x == 11'd0) begin
            if (t_y == Y0) begin
                vsub <= 5'd0; vrow <= 6'd0;
            end else if (vsub == 5'd29) begin
                vsub <= 5'd0; vrow <= vrow + 6'd1;
            end else
                vsub <= vsub + 5'd1;
        end
    end
    wire [5:0] hsub2 = {hsub, 1'b0};                       // font column = floor(hsub * 2 / 3)
    wire [2:0] s_xb  = (hsub2 >= 6'd21) ? 3'd7 : (hsub2 >= 6'd18) ? 3'd6 : (hsub2 >= 6'd15) ? 3'd5 :
                       (hsub2 >= 6'd12) ? 3'd4 : (hsub2 >= 6'd9)  ? 3'd3 : (hsub2 >= 6'd6)  ? 3'd2 :
                       (hsub2 >= 6'd3)  ? 3'd1 : 3'd0;
    reg  [3:0] s_yl;                                       // font row = floor(vsub * 8 / 15)
    always @* begin
        case (vsub)
            5'd0: s_yl = 4'd0;
            5'd1: s_yl = 4'd0;
            5'd2: s_yl = 4'd1;
            5'd3: s_yl = 4'd1;
            5'd4: s_yl = 4'd2;
            5'd5: s_yl = 4'd2;
            5'd6: s_yl = 4'd3;
            5'd7: s_yl = 4'd3;
            5'd8: s_yl = 4'd4;
            5'd9: s_yl = 4'd4;
            5'd10: s_yl = 4'd5;
            5'd11: s_yl = 4'd5;
            5'd12: s_yl = 4'd6;
            5'd13: s_yl = 4'd6;
            5'd14: s_yl = 4'd7;
            5'd15: s_yl = 4'd8;
            5'd16: s_yl = 4'd8;
            5'd17: s_yl = 4'd9;
            5'd18: s_yl = 4'd9;
            5'd19: s_yl = 4'd10;
            5'd20: s_yl = 4'd10;
            5'd21: s_yl = 4'd11;
            5'd22: s_yl = 4'd11;
            5'd23: s_yl = 4'd12;
            5'd24: s_yl = 4'd12;
            5'd25: s_yl = 4'd13;
            5'd26: s_yl = 4'd13;
            5'd27: s_yl = 4'd14;
            5'd28: s_yl = 4'd14;
            5'd29: s_yl = 4'd15;
            default: s_yl = 4'd15;
        endcase
    end

    // ---- CGA status: "display enable inactive" is approximated by being outside the text area,
    // the window where a real CGA lets software touch VRAM without snow.
    always @(posedge pclk) begin
        st_vblank <= (t_y >= Y0 + H);
        st_blank  <= !((t_x >= X0) && (t_x < X0 + W) && (t_y >= Y0) && (t_y < Y0 + H));
    end

    // ---- stage A
    wire [10:0] dx = t_x - X0;
    wire [9:0]  dy = t_y - Y0;
    wire        in_area_y = (t_y >= Y0) && (t_y < Y0 + H);
    wire        in_area = (t_x >= X0) && (t_x < X0 + W) && in_area_y;
    wire [6:0]  col = s_str ? hcol : dx[9:3];
    wire [5:0]  row = s_str ? vrow : dy[9:4];
    wire [2:0]  xb  = s_str ? s_xb : dx[2:0];
    wire [3:0]  yl  = s_str ? s_yl : dy[3:0];
    wire        row_first = s_str ? (vsub == 5'd0) : (dy[3:0] == 4'd0);   // first line of a row
    wire [13:0] rowoff = s_wide ? {1'b0, row, 7'b0}                    // row * 128
                                : {2'b0, row, 6'b0} + {4'b0, row, 4'b0};  // row * 80
    wire [7:0]  gline = {row[4:0], yl[3:1]};                // graphics line (0-199)
    wire [6:0]  gpair = gline[7:1];

    // ---- row fetch requests
    reg  [6:0]  last_pair;
    always @(posedge pclk) begin
        if (prst) begin
            fr_tgl <= 1'b0; fr_row <= 7'd0; last_pair <= 7'h7F;
        end else if (t_x == 11'd2) begin                            // (vrow/vsub are valid)
            last_pair <= in_area_y ? gpair : 7'h7F;
            if (t_y == 10'd780) begin                               // vertical blanking
                fr_row <= 7'd0; fr_tgl <= ~fr_tgl;
            end else if (s_gfx) begin
                if (in_area_y && gpair != last_pair && gpair < 7'd99) begin
                    fr_row <= gpair + 7'd1; fr_tgl <= ~fr_tgl;
                end
            end else if (in_area_y && row_first && row + 6'd1 < ROWS) begin
                fr_row <= {1'b0, row} + 7'd1; fr_tgl <= ~fr_tgl;
            end
        end
    end

    // ---- line buffer
    (* ramstyle = "M4K" *) reg [15:0] lbuf [0:255];
    reg [15:0] lb_q;
    always @(posedge lb_wclk) if (lb_we) lbuf[lb_waddr] <= lb_wdata;

    reg [13:0] a_cell;
    reg [7:0]  a_lb;
    reg [2:0]  a_xb;
    reg [3:0]  a_yl;
    reg        a_in, a_hs, a_vs, a_b1;
    always @(posedge pclk) begin
        a_cell <= s_start + rowoff + {7'b0, col};
        a_lb   <= s_gfx ? {gpair[0], gline[0], col[6:1]} : {row[0], col};
        a_b1   <= col[0];                   // graphics: the odd byte of the word
        a_xb   <= xb;
        a_yl   <= yl;
        a_in   <= in_area && s_ctl[1];
        a_hs   <= t_hs;
        a_vs   <= t_vs;
    end
    // ---- stage B: line buffer read
    reg [2:0]  b_xb;
    reg [3:0]  b_yl;
    reg        b_in, b_hs, b_vs, b_cur, b_b1;
    always @(posedge pclk) begin
        lb_q  <= lbuf[a_lb];
        b_b1  <= a_b1;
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

    reg [7:0]  c_font, c_gbits;
    reg [7:0]  c_attr;
    reg [2:0]  c_xb;
    reg        c_in, c_hs, c_vs, c_cur;
    always @(posedge pclk) begin
        c_font  <= font[{lb_q[7:0], b_yl}];
        c_gbits <= b_b1 ? lb_q[15:8] : lb_q[7:0];
        c_attr  <= s_gfx ? {4'h0, s_fg} : lb_q[15:8];
        c_xb    <= b_xb;
        c_in    <= b_in;
        c_hs    <= b_hs;
        c_vs    <= b_vs;
        c_cur   <= b_cur && !s_gfx && !s_cs[4] && cur_phase && (b_yl >= s_cs[3:0]) && (b_yl <= s_ce);
    end
    wire [7:0] c_bits = s_gfx ? c_gbits : c_font;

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
