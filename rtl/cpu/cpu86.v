// The 8088: MCL86's execution unit (rtl/mcl86/eu.v, unmodified, with its microcode ROM) and
// biu_sync, our bus interface unit with a synchronous byte bus.
//
// Bus: hold bus_req (with addr/we/io/inta/second/wdata) until bus_ack pulses; bus_rdata is
// sampled with bus_ack. One byte per transfer; 8088 word accesses arrive as two transfers.
//   bus_io:   I/O cycle (address in bus_addr[15:0])
//   bus_inta: interrupt acknowledge. Two per interrupt (bus_second = 0, then 1); the vector is
//             taken from the second, as with an 8259A.
//
// Speed: turbo = 1 runs at microcode speed. Otherwise each instruction takes at least its
// nominal 8088 cycle count, counted in units of cc_div core clocks (9 = 4.77 MHz, 6 = 7.16 MHz
// at 42.95 MHz).
module cpu86 (
    input  wire        clk,
    input  wire        rst,
    input  wire        turbo,
    input  wire [7:0]  cc_div,
    input  wire        nmi,
    input  wire        intr,

    output wire        bus_req,
    output wire [19:0] bus_addr,
    output wire        bus_we,
    output wire        bus_io,
    output wire        bus_inta,
    output wire        bus_second,
    output wire [7:0]  bus_wdata,
    input  wire        bus_ack,
    input  wire [7:0]  bus_rdata,

    output wire [15:0] dbg_cs,              // CS and the prefetch pointer (IP a few bytes ahead)
    output wire [15:0] dbg_ip
);
    assign dbg_cs = biu_cs;
    assign dbg_ip = pfq_addr_out;
    wire [15:0] eu_biu_command, eu_biu_dataout, eu_register_r3;
    wire        eu_prefix_lock, eu_flag_i;
    wire        biu_done, biu_clk_counter_zero, biu_nmi_caught, biu_nmi_debounce, biu_intr;
    wire [7:0]  pfq_top_byte;
    wire        pfq_empty;
    wire [15:0] pfq_addr_out;
    wire [15:0] biu_es, biu_ss, biu_cs, biu_ds, biu_rm, biu_reg, biu_return_data;
    wire [1:0]  biu_segment;

    mcl86_eu_core eu (
        .CORE_CLK_INT         (clk),
        .RESET_INT            (rst),
        .TEST_N_INT           (1'b1),
        .EU_BIU_COMMAND       (eu_biu_command),
        .EU_BIU_DATAOUT       (eu_biu_dataout),
        .EU_REGISTER_R3       (eu_register_r3),
        .EU_PREFIX_LOCK       (eu_prefix_lock),
        .EU_FLAG_I            (eu_flag_i),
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

    biu_sync biu (
        .CORE_CLK_INT         (clk),
        .RESET_INT            (rst),
        .NMI                  (nmi),
        .INTR                 (intr),
        .turbo                (turbo),
        .cc_div               (cc_div),
        .bus_req              (bus_req),
        .bus_addr             (bus_addr),
        .bus_we               (bus_we),
        .bus_io               (bus_io),
        .bus_inta             (bus_inta),
        .bus_second           (bus_second),
        .bus_wdata            (bus_wdata),
        .bus_ack              (bus_ack),
        .bus_rdata            (bus_rdata),
        .EU_BIU_COMMAND       (eu_biu_command),
        .EU_BIU_DATAOUT       (eu_biu_dataout),
        .EU_REGISTER_R3       (eu_register_r3),
        .EU_PREFIX_LOCK       (eu_prefix_lock),
        .BIU_DONE             (biu_done),
        .BIU_CLK_COUNTER_ZERO (biu_clk_counter_zero),
        .BIU_SEGMENT          (biu_segment),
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
