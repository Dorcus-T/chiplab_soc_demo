# USB3500 UTMI+ PHY constraints (2026-08-19)
# Requires matching ports in soc_top: usb_data[7:0], usb_clk, usb_rst_n,
# usb_txvalid, usb_txready, usb_rxvalid, usb_rxactive, usb_rxerror,
# usb_op_mode[1:0], usb_xcvrselect[1:0], usb_termselect, usb_dppulldown,
# usb_dmpulldown, usb_linestate[1:0]

set_property PACKAGE_PIN AA3 [get_ports {usb_data[0]}]
set_property PACKAGE_PIN AC3 [get_ports {usb_data[1]}]
set_property PACKAGE_PIN AE1 [get_ports {usb_data[2]}]
set_property PACKAGE_PIN AB4 [get_ports {usb_data[3]}]
set_property PACKAGE_PIN AD3 [get_ports {usb_data[4]}]
set_property PACKAGE_PIN AA4 [get_ports {usb_data[5]}]
set_property PACKAGE_PIN AC4 [get_ports {usb_data[6]}]
set_property PACKAGE_PIN AE2 [get_ports {usb_data[7]}]

set_property PACKAGE_PIN AA20 [get_ports usb_clk]
set_property PACKAGE_PIN AD23 [get_ports usb_rst_n]
set_property PACKAGE_PIN AF23 [get_ports usb_txvalid]
set_property PACKAGE_PIN AD21 [get_ports usb_txready]
set_property PACKAGE_PIN AF22 [get_ports usb_rxvalid]
set_property PACKAGE_PIN AB5  [get_ports usb_rxactive]
set_property PACKAGE_PIN AB2  [get_ports usb_rxerror]
set_property PACKAGE_PIN AC6  [get_ports {usb_op_mode[0]}]
set_property PACKAGE_PIN AF5  [get_ports {usb_op_mode[1]}]
set_property PACKAGE_PIN AD20 [get_ports {usb_xcvrselect[0]}]
set_property PACKAGE_PIN AF4  [get_ports {usb_xcvrselect[1]}]
set_property PACKAGE_PIN AE21 [get_ports usb_termselect]
set_property PACKAGE_PIN AC2  [get_ports usb_dppulldown]
set_property PACKAGE_PIN AC1  [get_ports usb_dmpulldown]
set_property PACKAGE_PIN AA5  [get_ports {usb_linestate[0]}]
set_property PACKAGE_PIN AE5  [get_ports {usb_linestate[1]}]

set_property IOSTANDARD LVCMOS33 [get_ports {usb_data[*]}]
set_property IOSTANDARD LVCMOS33 [get_ports usb_clk]
set_property IOSTANDARD LVCMOS33 [get_ports usb_rst_n]
set_property IOSTANDARD LVCMOS33 [get_ports usb_txvalid]
set_property IOSTANDARD LVCMOS33 [get_ports usb_txready]
set_property IOSTANDARD LVCMOS33 [get_ports usb_rxvalid]
set_property IOSTANDARD LVCMOS33 [get_ports usb_rxactive]
set_property IOSTANDARD LVCMOS33 [get_ports usb_rxerror]
set_property IOSTANDARD LVCMOS33 [get_ports {usb_op_mode[*]}]
set_property IOSTANDARD LVCMOS33 [get_ports {usb_xcvrselect[*]}]
set_property IOSTANDARD LVCMOS33 [get_ports usb_termselect]
set_property IOSTANDARD LVCMOS33 [get_ports usb_dppulldown]
set_property IOSTANDARD LVCMOS33 [get_ports usb_dmpulldown]
set_property IOSTANDARD LVCMOS33 [get_ports {usb_linestate[*]}]
# USB 60MHz input clock from USB3500 CLKOUT
create_clock -period 16.667 -name usb_clk [get_ports usb_clk]

# 33MHz AXI clock and 60MHz USB clock are asynchronous (AXI CDC)
set_clock_groups -asynchronous \
  -group [get_clocks -include_generated_clocks clk_out2_clk_pll_33] \
  -group [get_clocks usb_clk]