// MCL86 fit test (M0): the EU and the minimum-mode BIU alone, to get real LE, M4K and Fmax numbers
// before the SoC is designed around them.
//
// The free Quartus edition has no virtual pins, so the CPU's pins are internal: inputs come from
// an LFSR (so synthesis can't treat them as constant), and every output is XOR-folded into one
// register on LED1. Only the clock pin and LED1 are used. It's safe to flash, but there's nothing
// to see; it exists for the reports.
//
// The 8088 "CLK" pin input is a divider: biu_min samples it with CORE_CLK_INT and runs pin-accurate
// bus cycles from its edges. MULT 2 (42.95 MHz) with CPU_DIV 6 gives 7.16 MHz.
module mcl86_fit #(
    parameter MULT    = 2,
    parameter CPU_DIV = 6
) (
    input  wire clk_21m,                    // PIN_28
    output reg  led0                        // PIN_43
);
    wire clk;
    wire pll_locked;

    sys_pll #(.MULT(MULT)) pll (
        .inclk0 (clk_21m),
        .c0     (clk),
        .locked (pll_locked)
    );

    reg [1:0] rst_pipe;
    always @(posedge clk)
        rst_pipe <= {rst_pipe[0], ~pll_locked};
    wire rst = rst_pipe[1];

    // Stimulus for the CPU's input pins.
    reg [31:0] lfsr = 32'h1;
    always @(posedge clk)
        lfsr <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
    wire       ready_in = lfsr[3];
    wire       nmi      = lfsr[7];
    wire       intr     = lfsr[11];
    wire       test_n   = lfsr[13];
    wire [7:0] ad_in    = lfsr[31:24];

    wire        inta_n, ale, rd_n, wr_n, iom, dtr, den, ad_oe, flag_i;
    wire [19:0] ad_out;
    wire [1:0]  segment;
    always @(posedge clk)
        led0 <= ^{inta_n, ale, rd_n, wr_n, iom, dtr, den, ad_oe, flag_i, ad_out, segment};

    reg [3:0] cdiv;
    reg       cpu_clk;
    always @(posedge clk) begin
        if (cdiv == CPU_DIV - 1)
            cdiv <= 4'd0;
        else
            cdiv <= cdiv + 4'd1;
        cpu_clk <= (cdiv < CPU_DIV / 2);
    end

    // EU <-> BIU
    wire [15:0] eu_biu_command, eu_biu_dataout, eu_register_r3;
    wire        eu_prefix_lock;
    wire        biu_done, biu_clk_counter_zero, biu_nmi_caught, biu_nmi_debounce, biu_intr;
    wire [7:0]  pfq_top_byte;
    wire        pfq_empty;
    wire [15:0] pfq_addr_out;
    wire [15:0] biu_es, biu_ss, biu_cs, biu_ds, biu_rm, biu_reg, biu_return_data;

    mcl86_eu_core eu (
        .CORE_CLK_INT         (clk),
        .RESET_INT            (rst),
        .TEST_N_INT           (test_n),
        .EU_BIU_COMMAND       (eu_biu_command),
        .EU_BIU_DATAOUT       (eu_biu_dataout),
        .EU_REGISTER_R3       (eu_register_r3),
        .EU_PREFIX_LOCK       (eu_prefix_lock),
        .EU_FLAG_I            (flag_i),
        .BIU_DONE             (biu_done),
        .BIU_CLK_COUNTER_ZERO (biu_clk_counter_zero),
        .BIU_NMI_CAUGHT       (biu_nmi_caught),
        .BIU_NMI_DEBOUNCE     (biu_nmi_debounce),
        .BIU_INTR             (biu_intr),
        .PFQ_TOP_BYTE         (pfq_top_byte),
        .PFQ_EMPTY            (pfq_empty),
        .PFQ_ADDR_OUT         (pfq_addr_out),
        .BIU_REGISTER_ES      (biu_es),
        .BIU_REGISTER_SS      (biu_ss),
        .BIU_REGISTER_CS      (biu_cs),
        .BIU_REGISTER_DS      (biu_ds),
        .BIU_REGISTER_RM      (biu_rm),
        .BIU_REGISTER_REG     (biu_reg),
        .BIU_RETURN_DATA      (biu_return_data)
    );

    biu_min biu (
        .CORE_CLK_INT         (clk),
        .CLK                  (cpu_clk),
        .RESET_INT            (rst),
        .READY_IN             (ready_in),
        .NMI                  (nmi),
        .INTR                 (intr),
        .INTA_n               (inta_n),
        .ALE                  (ale),
        .RD_n                 (rd_n),
        .WR_n                 (wr_n),
        .IOM                  (iom),
        .DTR                  (dtr),
        .DEN                  (den),
        .AD_OE                (ad_oe),
        .AD_OUT               (ad_out),
        .AD_IN                (ad_in),
        .EU_BIU_COMMAND       (eu_biu_command),
        .EU_BIU_DATAOUT       (eu_biu_dataout),
        .EU_REGISTER_R3       (eu_register_r3),
        .EU_PREFIX_LOCK       (eu_prefix_lock),
        .BIU_DONE             (biu_done),
        .BIU_CLK_COUNTER_ZERO (biu_clk_counter_zero),
        .BIU_SEGMENT          (segment),
        .BIU_NMI_CAUGHT       (biu_nmi_caught),
        .BIU_NMI_DEBOUNCE     (biu_nmi_debounce),
        .BIU_INTR             (biu_intr),
        .PFQ_TOP_BYTE         (pfq_top_byte),
        .PFQ_EMPTY            (pfq_empty),
        .PFQ_ADDR_OUT         (pfq_addr_out),
        .BIU_REGISTER_ES      (biu_es),
        .BIU_REGISTER_SS      (biu_ss),
        .BIU_REGISTER_CS      (biu_cs),
        .BIU_REGISTER_DS      (biu_ds),
        .BIU_REGISTER_RM      (biu_rm),
        .BIU_REGISTER_REG     (biu_reg),
        .BIU_RETURN_DATA      (biu_return_data)
    );
endmodule
