/*------------------------------------------------------------------------------
--------------------------------------------------------------------------------
 VGA 控制器（640x480@60Hz）
 - 输入 100MHz 时钟，pixel_en 每 4 拍产生一次，等效 25MHz 像素时钟
 - 输出 RGB444 + hsync/vsync + de
 - fb_mode=1：从 framebuffer FIFO 读取 RGB565 像素
 - fb_mode=0：输出 8 条彩色竖条（Phase 1 自检模式）
--------------------------------------------------------------------------------
------------------------------------------------------------------------------*/

`timescale 1ns/1ps

module vga_ctrl (
    input  wire        clk,        // 100 MHz
    input  wire        rst_n,      // active-low reset
    input  wire        pixel_en,   // 25MHz pixel enable pulse
    input  wire        fb_mode,    // 0: color bars, 1: framebuffer
    input  wire [15:0] fb_data,    // RGB565 pixel from framebuffer FIFO
    input  wire        fb_valid,   // FIFO has data
    output wire        fb_rd_en,   // consume one pixel
    output wire        frame_start,// pulse at end of frame, for DMA resync
    output reg         hsync,      // active-low horizontal sync
    output reg         vsync,      // active-low vertical sync
    output reg         de,         // display enable
    output reg [3:0]   vga_r,      // red   4-bit
    output reg [3:0]   vga_g,      // green 4-bit
    output reg [3:0]   vga_b       // blue  4-bit
);

    // 640x480@60Hz 标准时序参数
    localparam H_ACT   = 640;
    localparam H_FRONT = 16;
    localparam H_SYNC  = 96;
    localparam H_BACK  = 48;
    localparam H_TOTAL = H_ACT + H_FRONT + H_SYNC + H_BACK; // 800
    localparam V_ACT   = 480;
    localparam V_FRONT = 10;
    localparam V_SYNC  = 2;
    localparam V_BACK  = 33;
    localparam V_TOTAL = V_ACT + V_FRONT + V_SYNC + V_BACK; // 525

    reg [9:0] h_cnt;
    reg [9:0] v_cnt;

    wire h_active = (h_cnt < H_ACT);
    wire v_active = (v_cnt < V_ACT);
    wire h_sync_zone = (h_cnt >= H_ACT + H_FRONT) && (h_cnt < H_ACT + H_FRONT + H_SYNC);
    wire v_sync_zone = (v_cnt >= V_ACT + V_FRONT) && (v_cnt < V_ACT + V_FRONT + V_SYNC);

    // 行/场计数器：仅在 pixel_en 时前进
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            h_cnt <= 10'd0;
            v_cnt <= 10'd0;
        end
        else if (pixel_en) begin
            if (h_cnt == H_TOTAL - 1) begin
                h_cnt <= 10'd0;
                if (v_cnt == V_TOTAL - 1)
                    v_cnt <= 10'd0;
                else
                    v_cnt <= v_cnt + 10'd1;
            end
            else begin
                h_cnt <= h_cnt + 10'd1;
            end
        end
    end

    assign fb_rd_en = pixel_en & h_active & v_active & fb_valid;
    // 在进入垂直消隐的第一拍发帧同步，给 DMA 留出整个消隐期重新填充 FIFO
    assign frame_start = pixel_en & (h_cnt == 10'd0) & (v_cnt == V_ACT);

    // 输出同步/消隐/像素
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            hsync <= 1'b1;
            vsync <= 1'b1;
            de    <= 1'b0;
            vga_r <= 4'h0;
            vga_g <= 4'h0;
            vga_b <= 4'h0;
        end
        else if (pixel_en) begin
            hsync <= ~h_sync_zone;
            vsync <= ~v_sync_zone;
            de    <= h_active & v_active;

            if (h_active && v_active) begin
                if (fb_mode && fb_valid) begin
                    // RGB565 -> RGB444
                    vga_r <= fb_data[15:12];
                    vga_g <= fb_data[10:7];
                    vga_b <= fb_data[4:1];
                end
                else if (fb_mode) begin
                    // FIFO 空：黑色
                    vga_r <= 4'h0;
                    vga_g <= 4'h0;
                    vga_b <= 4'h0;
                end
                else begin
                    // Phase 1 彩条自检
                    if      (h_cnt < 10'd80)   {vga_r, vga_g, vga_b} <= 12'hF00; // 红
                    else if (h_cnt < 10'd160)  {vga_r, vga_g, vga_b} <= 12'hF80; // 橙
                    else if (h_cnt < 10'd240)  {vga_r, vga_g, vga_b} <= 12'hFF0; // 黄
                    else if (h_cnt < 10'd320)  {vga_r, vga_g, vga_b} <= 12'h0F0; // 绿
                    else if (h_cnt < 10'd400)  {vga_r, vga_g, vga_b} <= 12'h0FF; // 青
                    else if (h_cnt < 10'd480)  {vga_r, vga_g, vga_b} <= 12'h00F; // 蓝
                    else if (h_cnt < 10'd560)  {vga_r, vga_g, vga_b} <= 12'hF0F; // 品红
                    else                       {vga_r, vga_g, vga_b} <= 12'hFFF; // 白
                end
            end
            else begin
                vga_r <= 4'h0;
                vga_g <= 4'h0;
                vga_b <= 4'h0;
            end
        end
    end

endmodule
