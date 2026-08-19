`timescale 1ns/1ps
// USB3500 UTMI+ PHY wrapper around ultraembedded core_usb_host
// - DATA[7:0] is bidirectional; FPGA drives when PHY RXACTIVE is low,
//   releases to high-Z when RXACTIVE is high.
// - PHY RESET# is active-low, generated from rst_i (active high).
module usb_host_wrapper #(
    parameter USB_CLK_FREQ = 60000000
) (
    input  wire        clk_i,          // 60MHz from USB3500 CLKOUT
    input  wire        rst_i,          // high active reset

    // AXI4-Lite slave
    input  wire        cfg_awvalid_i,
    input  wire [31:0] cfg_awaddr_i,
    input  wire        cfg_wvalid_i,
    input  wire [31:0] cfg_wdata_i,
    input  wire [3:0]  cfg_wstrb_i,
    input  wire        cfg_bready_i,
    input  wire        cfg_arvalid_i,
    input  wire [31:0] cfg_araddr_i,
    input  wire        cfg_rready_i,
    output wire        cfg_awready_o,
    output wire        cfg_wready_o,
    output wire        cfg_bvalid_o,
    output wire [1:0]  cfg_bresp_o,
    output wire        cfg_arready_o,
    output wire        cfg_rvalid_o,
    output wire [31:0] cfg_rdata_o,
    output wire [1:0]  cfg_rresp_o,
    output wire        intr_o,

    // UTMI+ to USB3500
    inout  wire [7:0]  utmi_data,
    output wire        utmi_txvalid_o,
    input  wire        utmi_txready_i,
    input  wire        utmi_rxvalid_i,
    input  wire        utmi_rxactive_i,
    input  wire        utmi_rxerror_i,
    input  wire [1:0]  utmi_linestate_i,
    output wire [1:0]  utmi_op_mode_o,
    output wire [1:0]  utmi_xcvrselect_o,
    output wire        utmi_termselect_o,
    output wire        utmi_dppulldown_o,
    output wire        utmi_dmpulldown_o,
    output wire        phy_rst_n_o
);

    wire [7:0] utmi_data_in;
    wire [7:0] utmi_data_out;
    wire       data_oe = ~utmi_rxactive_i; // FPGA drives when PHY is not receiving

    assign utmi_data     = data_oe ? utmi_data_out : 8'bz;
    assign utmi_data_in   = utmi_data;
    assign phy_rst_n_o    = ~rst_i;

    usbh_host #(.USB_CLK_FREQ(USB_CLK_FREQ)) u_usb (
        .clk_i              (clk_i),
        .rst_i              (rst_i),
        .cfg_awvalid_i      (cfg_awvalid_i),
        .cfg_awaddr_i       (cfg_awaddr_i),
        .cfg_wvalid_i       (cfg_wvalid_i),
        .cfg_wdata_i        (cfg_wdata_i),
        .cfg_wstrb_i        (cfg_wstrb_i),
        .cfg_bready_i       (cfg_bready_i),
        .cfg_arvalid_i      (cfg_arvalid_i),
        .cfg_araddr_i       (cfg_araddr_i),
        .cfg_rready_i       (cfg_rready_i),
        .utmi_data_in_i     (utmi_data_in),
        .utmi_txready_i     (utmi_txready_i),
        .utmi_rxvalid_i     (utmi_rxvalid_i),
        .utmi_rxactive_i    (utmi_rxactive_i),
        .utmi_rxerror_i     (utmi_rxerror_i),
        .utmi_linestate_i   (utmi_linestate_i),
        .cfg_awready_o      (cfg_awready_o),
        .cfg_wready_o       (cfg_wready_o),
        .cfg_bvalid_o       (cfg_bvalid_o),
        .cfg_bresp_o        (cfg_bresp_o),
        .cfg_arready_o      (cfg_arready_o),
        .cfg_rvalid_o       (cfg_rvalid_o),
        .cfg_rdata_o        (cfg_rdata_o),
        .cfg_rresp_o        (cfg_rresp_o),
        .intr_o             (intr_o),
        .utmi_data_out_o    (utmi_data_out),
        .utmi_txvalid_o     (utmi_txvalid_o),
        .utmi_op_mode_o     (utmi_op_mode_o),
        .utmi_xcvrselect_o  (utmi_xcvrselect_o),
        .utmi_termselect_o  (utmi_termselect_o),
        .utmi_dppulldown_o  (utmi_dppulldown_o),
        .utmi_dmpulldown_o  (utmi_dmpulldown_o)
    );

endmodule