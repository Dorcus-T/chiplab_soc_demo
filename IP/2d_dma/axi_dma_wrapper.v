/*------------------------------------------------------------------------------
  axi_dma_wrapper.v - atfox272 2D DMA adapted for LoongArch SoC
  - 32-bit AXI4 master (source+dest)
  - AXI4 slave config mapped at 0x1fea0000
  - Wrapper supplies AXI signals not exposed by axi_dma:
    awsize/arsize=2, wstrb=4'hF, cache/prot/qos/lock constants
------------------------------------------------------------------------------*/
`timescale 1ns/1ps

module axi_dma_wrapper (
    input  wire        aclk,
    input  wire        aresetn,

    // ---------------- AXI4 slave (CPU config) ----------------
    input  wire [3 :0] s_awid,
    input  wire [31:0] s_awaddr,
    input  wire [7 :0] s_awlen,
    input  wire [1 :0] s_awburst,
    input  wire        s_awvalid,
    output wire        s_awready,
    input  wire [31:0] s_wdata,
    input  wire        s_wlast,
    input  wire        s_wvalid,
    output wire        s_wready,
    output wire [3 :0] s_bid,
    output wire [1 :0] s_bresp,
    output wire        s_bvalid,
    input  wire        s_bready,
    input  wire [3 :0] s_arid,
    input  wire [31:0] s_araddr,
    input  wire [7 :0] s_arlen,
    input  wire [1 :0] s_arburst,
    input  wire        s_arvalid,
    output wire        s_arready,
    output wire [3 :0] s_rid,
    output wire [31:0] s_rdata,
    output wire [1 :0] s_rresp,
    output wire        s_rlast,
    output wire        s_rvalid,
    input  wire        s_rready,

    // ---------------- AXI4 master (DDR) ----------------
    output wire [3 :0] m_awid,
    output wire [31:0] m_awaddr,
    output wire [7 :0] m_awlen,
    output wire [2 :0] m_awsize,
    output wire [1 :0] m_awburst,
    output wire        m_awlock,
    output wire [3 :0] m_awcache,
    output wire [2 :0] m_awprot,
    output wire [3 :0] m_awqos,
    output wire        m_awvalid,
    input  wire        m_awready,
    output wire [31:0] m_wdata,
    output wire [3 :0] m_wstrb,
    output wire        m_wlast,
    output wire        m_wvalid,
    input  wire        m_wready,
    input  wire [3 :0] m_bid,
    input  wire [1 :0] m_bresp,
    input  wire        m_bvalid,
    output wire        m_bready,
    output wire [3 :0] m_arid,
    output wire [31:0] m_araddr,
    output wire [7 :0] m_arlen,
    output wire [2 :0] m_arsize,
    output wire [1 :0] m_arburst,
    output wire        m_arlock,
    output wire [3 :0] m_arcache,
    output wire [2 :0] m_arprot,
    output wire [3 :0] m_arqos,
    output wire        m_arvalid,
    input  wire        m_arready,
    input  wire [3 :0] m_rid,
    input  wire [31:0] m_rdata,
    input  wire [1 :0] m_rresp,
    input  wire        m_rlast,
    input  wire        m_rvalid,
    output wire        m_rready,

    output wire        irq,
    output wire        trap
);

    // AXI-Stream ports are unused in AXI4<->AXI4 mode; tie off.
    wire [3:0]  s_tid_i    = 4'b0;
    wire [1:0]  s_tdest_i  = 2'b0;
    wire [31:0] s_tdata_i  = 32'b0;
    wire [3:0]  s_tkeep_i  = 4'b0;
    wire [3:0]  s_tstrb_i  = 4'b0;
    wire        s_tlast_i  = 1'b0;
    wire        s_tvalid_i = 1'b0;
    wire        s_tready_o;
    wire [3:0]  m_tid_o;
    wire [1:0]  m_tdest_o;
    wire [31:0] m_tdata_o;
    wire [3:0]  m_tkeep_o;
    wire [3:0]  m_tstrb_o;
    wire        m_tlast_o;
    wire        m_tvalid_o;
    wire        m_tready_i = 1'b0;

    axi_dma #(
        .DMA_BASE_ADDR    (32'h1fea_0000),
        .DMA_CHN_NUM      (1),
        .DMA_LENGTH_W     (16),
        .DMA_DESC_DEPTH   (4),
        .DMA_CHN_ARB_W    (3),
        .ROB_EN           (0),
        .DESC_QUEUE_TYPE  ("FLIPFLOP-BASED"),
        .SRC_IF_TYPE      ("AXI4"),
        .SRC_ADDR_W       (32),
        .SRC_TDEST_W      (2),
        .ATX_SRC_DATA_W   (32),
        .DST_IF_TYPE      ("AXI4"),
        .DST_ADDR_W       (32),
        .DST_TDEST_W      (2),
        .ATX_DST_DATA_W   (32),
        .S_DATA_W         (32),
        .S_ADDR_W         (32),
        .MST_ID_W         (4),
        .ATX_LEN_W        (8),
        .ATX_SIZE_W       (3),
        .ATX_RESP_W       (2),
        .ATX_SRC_BYTE_AMT (4),
        .ATX_DST_BYTE_AMT (4),
        .ATX_NUM_OSTD     (2),
        .ATX_INTL_DEPTH   (16)
    ) u_dma (
        .aclk        (aclk),
        .aresetn     (aresetn),

        .s_awid_i    (s_awid),
        .s_awaddr_i  (s_awaddr),
        .s_awburst_i (s_awburst),
        .s_awlen_i   (s_awlen),
        .s_awvalid_i (s_awvalid),
        .s_awready_o (s_awready),
        .s_wdata_i   (s_wdata),
        .s_wlast_i   (s_wlast),
        .s_wvalid_i  (s_wvalid),
        .s_wready_o  (s_wready),
        .s_bid_o     (s_bid),
        .s_bresp_o   (s_bresp),
        .s_bvalid_o  (s_bvalid),
        .s_bready_i  (s_bready),
        .s_arid_i    (s_arid),
        .s_araddr_i  (s_araddr),
        .s_arburst_i (s_arburst),
        .s_arlen_i   (s_arlen),
        .s_arvalid_i (s_arvalid),
        .s_arready_o (s_arready),
        .s_rid_o     (s_rid),
        .s_rdata_o   (s_rdata),
        .s_rresp_o   (s_rresp),
        .s_rlast_o   (s_rlast),
        .s_rvalid_o  (s_rvalid),
        .s_rready_i  (s_rready),

        .m_arid_o    (m_arid),
        .m_araddr_o  (m_araddr),
        .m_arlen_o   (m_arlen),
        .m_arburst_o (m_arburst),
        .m_arvalid_o (m_arvalid),
        .m_arready_i (m_arready),
        .m_rid_i     (m_rid),
        .m_rdata_i   (m_rdata),
        .m_rresp_i   (m_rresp),
        .m_rlast_i   (m_rlast),
        .m_rvalid_i  (m_rvalid),
        .m_rready_o  (m_rready),

        .s_tid_i     (s_tid_i),
        .s_tdest_i   (s_tdest_i),
        .s_tdata_i   (s_tdata_i),
        .s_tkeep_i   (s_tkeep_i),
        .s_tstrb_i   (s_tstrb_i),
        .s_tlast_i   (s_tlast_i),
        .s_tvalid_i  (s_tvalid_i),
        .s_tready_o  (s_tready_o),

        .m_awid_o    (m_awid),
        .m_awaddr_o  (m_awaddr),
        .m_awlen_o   (m_awlen),
        .m_awburst_o (m_awburst),
        .m_awvalid_o (m_awvalid),
        .m_awready_i (m_awready),
        .m_wdata_o   (m_wdata),
        .m_wlast_o   (m_wlast),
        .m_wvalid_o  (m_wvalid),
        .m_wready_i  (m_wready),
        .m_bid_i     (m_bid),
        .m_bresp_i   (m_bresp),
        .m_bvalid_i  (m_bvalid),
        .m_bready_o  (m_bready),

        .m_tid_o     (m_tid_o),
        .m_tdest_o   (m_tdest_o),
        .m_tdata_o   (m_tdata_o),
        .m_tkeep_o   (m_tkeep_o),
        .m_tstrb_o   (m_tstrb_o),
        .m_tlast_o   (m_tlast_o),
        .m_tvalid_o  (m_tvalid_o),
        .m_tready_i  (m_tready_i),

        .irq         (irq),
        .trap        (trap)
    );

    // Signals not exposed by axi_dma core
    assign m_awsize  = 3'b010;
    assign m_awlock  = 1'b0;
    assign m_awcache = 4'b0011;
    assign m_awprot  = 3'b000;
    assign m_awqos   = 4'b0000;
    assign m_wstrb   = 4'b1111;
    assign m_arsize  = 3'b010;
    assign m_arlock  = 1'b0;
    assign m_arcache = 4'b0011;
    assign m_arprot  = 3'b000;
    assign m_arqos   = 4'b0000;

endmodule
