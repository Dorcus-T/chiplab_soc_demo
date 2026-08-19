/*------------------------------------------------------------------------------
--------------------------------------------------------------------------------
 VGA/DMA 寄存器控制（AXI4-Lite 风格从端口）
 - 地址映射：0x1fe90000
   0x00 FB_ADDR   显存基地址（DDR3 物理地址）
   0x04 FB_STRIDE 每行字节数
   0x08 CTRL      控制：bit0 = framebuffer 模式使能（0=彩条，1=framebuffer）
   0x0C STATUS    只读状态
 - 参考 IP/CONFREG/confreg_syn.v 的 AXI slave 写法
--------------------------------------------------------------------------------
------------------------------------------------------------------------------*/

`timescale 1ns/1ps

module vga_regs #(
    parameter [31:0] FB_ADDR_DEFAULT   = 32'h0600_0000,
    parameter [31:0] FB_STRIDE_DEFAULT = 32'd1280
) (
    input  wire        aclk,
    input  wire        aresetn,

    // AXI4 slave write address channel
    input  wire [3 :0] s_awid,
    input  wire [31:0] s_awaddr,
    input  wire [7 :0] s_awlen,
    input  wire [2 :0] s_awsize,
    input  wire [1 :0] s_awburst,
    input  wire        s_awlock,
    input  wire [3 :0] s_awcache,
    input  wire [2 :0] s_awprot,
    input  wire        s_awvalid,
    output wire        s_awready,

    // AXI4 slave write data channel
    input  wire [3 :0] s_wid,
    input  wire [31:0] s_wdata,
    input  wire [3 :0] s_wstrb,
    input  wire        s_wlast,
    input  wire        s_wvalid,
    output reg         s_wready,

    // AXI4 slave write response channel
    output wire [3 :0] s_bid,
    output wire [1 :0] s_bresp,
    output reg         s_bvalid,
    input  wire        s_bready,

    // AXI4 slave read address channel
    input  wire [3 :0] s_arid,
    input  wire [31:0] s_araddr,
    input  wire [7 :0] s_arlen,
    input  wire [2 :0] s_arsize,
    input  wire [1 :0] s_arburst,
    input  wire        s_arlock,
    input  wire [3 :0] s_arcache,
    input  wire [2 :0] s_arprot,
    input  wire        s_arvalid,
    output wire        s_arready,

    // AXI4 slave read data channel
    output wire [3 :0] s_rid,
    output reg  [31:0] s_rdata,
    output wire [1 :0] s_rresp,
    output reg         s_rlast,
    output reg         s_rvalid,
    input  wire        s_rready,

    // VGA/DMA configuration outputs
    output reg  [31:0] fb_addr,
    output reg  [31:0] fb_stride,
    output reg  [31:0] ctrl,

    // Status output (bit0: swap pending)
    output wire [31:0] status,

    // Frame-start pulse from VGA controller (latches pending FB_ADDR)
    input  wire        frame_start
);

    reg busy;
    reg write;
    reg R_or_W;

    wire ar_enter = s_arvalid & s_arready;
    wire r_retire = s_rvalid & s_rready & s_rlast;
    wire aw_enter = s_awvalid & s_awready;
    wire w_enter  = s_wvalid & s_wready & s_wlast;
    wire b_retire = s_bvalid & s_bready;

    assign s_arready = ~busy & (!R_or_W | !s_awvalid);
    assign s_awready = ~busy & ( R_or_W | !s_arvalid);

    always @(posedge aclk) begin
        if (~aresetn)
            busy <= 1'b0;
        else if (ar_enter | aw_enter)
            busy <= 1'b1;
        else if (r_retire | b_retire)
            busy <= 1'b0;
    end

    reg [3 :0] buf_id;
    reg [31:0] buf_addr;
    reg [31:0] fb_addr_next;
    reg        swap_pending;
    reg        swap_commit;
    reg [7 :0] buf_len;
    reg [2 :0] buf_size;
    reg [1 :0] buf_burst;
    reg        buf_lock;
    reg [3 :0] buf_cache;
    reg [2 :0] buf_prot;

    always @(posedge aclk) begin
        if (~aresetn) begin
            R_or_W    <= 1'b0;
            buf_id    <= 4'b0;
            buf_addr  <= 32'b0;
            buf_len   <= 8'b0;
            buf_size  <= 3'b0;
            buf_burst <= 2'b0;
            buf_lock  <= 1'b0;
            buf_cache <= 4'b0;
            buf_prot  <= 3'b0;
        end
        else if (ar_enter | aw_enter) begin
            R_or_W    <= ar_enter;
            buf_id    <= ar_enter ? s_arid   : s_awid;
            buf_addr  <= ar_enter ? s_araddr : s_awaddr;
            buf_len   <= ar_enter ? s_arlen  : s_awlen;
            buf_size  <= ar_enter ? s_arsize : s_awsize;
            buf_burst <= ar_enter ? s_arburst: s_awburst;
            buf_lock  <= ar_enter ? s_arlock : s_awlock;
            buf_cache <= ar_enter ? s_arcache: s_awcache;
            buf_prot  <= ar_enter ? s_arprot : s_awprot;
        end
    end

    always @(posedge aclk) begin
        if (~aresetn)
            write <= 1'b0;
        else if (aw_enter)
            write <= 1'b1;
        else if (ar_enter)
            write <= 1'b0;
    end

    always @(posedge aclk) begin
        if (~aresetn)
            s_wready <= 1'b0;
        else if (aw_enter)
            s_wready <= 1'b1;
        else if (w_enter & s_wlast)
            s_wready <= 1'b0;
    end

    // Registers: two-stage pending swap.
    //   write: fb_addr_next <= wdata, swap_pending=1, swap_commit=0
    //   1st frame_start: fb_addr <= fb_addr_next, swap_commit=1
    //   2nd frame_start: swap_pending=0, swap_commit=0
    // frame_start is evaluated first; a same-cycle write overrides commit to 0
    // so the newly written address is not lost.
    always @(posedge aclk) begin
        if (~aresetn) begin
            fb_addr      <= FB_ADDR_DEFAULT;
            fb_addr_next <= FB_ADDR_DEFAULT;
            fb_stride    <= FB_STRIDE_DEFAULT;
            ctrl         <= 32'd0;
            swap_pending <= 1'b0;
            swap_commit  <= 1'b0;
        end
        else begin
            if (frame_start) begin
                if (swap_commit) begin
                    swap_pending <= 1'b0;
                    swap_commit  <= 1'b0;
                end
                else if (swap_pending) begin
                    fb_addr      <= fb_addr_next;
                    swap_commit  <= 1'b1;
                end
            end

            if (w_enter) begin
                case (buf_addr[5:2])
                    4'd0: begin
                        fb_addr_next <= s_wdata;
                        swap_pending <= 1'b1;
                        swap_commit  <= 1'b0;
                    end
                    4'd1:    fb_stride <= s_wdata;
                    4'd2:    ctrl      <= s_wdata;
                    default: ;
                endcase
            end
        end
    end

    assign status = {31'd0, swap_pending};

    wire [31:0] rdata_d =
        (buf_addr[5:2] == 4'd0) ? fb_addr   :
        (buf_addr[5:2] == 4'd1) ? fb_stride :
        (buf_addr[5:2] == 4'd2) ? ctrl      :
        (buf_addr[5:2] == 4'd3) ? status    : 32'd0;

    always @(posedge aclk) begin
        if (~aresetn) begin
            s_rdata  <= 32'b0;
            s_rvalid <= 1'b0;
            s_rlast  <= 1'b0;
        end
        else if (busy & !write & !r_retire) begin
            s_rdata  <= rdata_d;
            s_rvalid <= 1'b1;
            s_rlast  <= 1'b1;
        end
        else if (r_retire) begin
            s_rvalid <= 1'b0;
        end
    end

    always @(posedge aclk) begin
        if (~aresetn)
            s_bvalid <= 1'b0;
        else if (w_enter)
            s_bvalid <= 1'b1;
        else if (b_retire)
            s_bvalid <= 1'b0;
    end

    assign s_rid   = buf_id;
    assign s_bid   = buf_id;
    assign s_bresp = 2'b00;
    assign s_rresp = 2'b00;

endmodule
