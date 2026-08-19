/*------------------------------------------------------------------------------
--------------------------------------------------------------------------------
 VGA 显示 DMA
 - AXI4 读主端口，从 DDR3 连续读取 framebuffer（RGB565）
 - 内部 32bit 同步 FIFO + 像素解包，向 VGA 控制器输出 16bit RGB565
 - Phase 3：fb_base/dma_en 由 CPU 寄存器控制（vga_regs）
--------------------------------------------------------------------------------
------------------------------------------------------------------------------*/

`timescale 1ns/1ps

module vga_dma #(
    parameter [31:0] FB_BASE      = 32'h0600_0000,
    parameter [31:0] FB_SIZE      = 32'd614400,          // 640*480*2
    parameter        BURST_LEN    = 16,                  // 16 beats * 4B = 64B
    parameter        FIFO_DEPTH   = 1024,                // 32-bit words = 2048 pixels
    parameter        FIFO_AW      = 10,
    parameter [31:0] FILL_THRESHOLD = FIFO_DEPTH - 8*BURST_LEN
) (
    input  wire        clk,
    input  wire        rst_n,

    // CPU configuration
    input  wire [31:0] fb_base,   // framebuffer base address (DDR3 physical)
    input  wire        dma_en,    // 1: DMA fetch enabled
    input  wire        frame_start, // end-of-frame pulse from VGA controller

    // AXI read master
    output wire [3:0]  arid,
    output wire [31:0] araddr,
    output wire [7:0]  arlen,
    output wire [2:0]  arsize,
    output wire [1:0]  arburst,
    output wire [1:0]  arlock,
    output wire [3:0]  arcache,
    output wire [2:0]  arprot,
    output wire        arvalid,
    input  wire        arready,
    input  wire [3:0]  rid,
    input  wire [31:0] rdata,
    input  wire [1:0]  rresp,
    input  wire        rlast,
    input  wire        rvalid,
    output wire        rready,

    // Pixel output to VGA controller
    output wire [15:0] fb_data,
    output wire        fb_valid,
    input  wire        fb_rd_en
);

    localparam [31:0] BURST_BYTES = BURST_LEN * 4;
    reg  [31:0] fb_base_cur;
    wire [31:0] fb_limit = fb_base_cur + FB_SIZE;

    // ------------------------------------------------------------------ AXI AR
    reg        ar_busy;
    reg        sync_pending;
    reg [31:0] rd_addr;

    wire [31:0] next_addr = rd_addr + BURST_BYTES;
    // 提前预取：FIFO 余量低于阈值就继续读，避免 AXI 延迟造成下溢
    wire        need_fill = dma_en && !ar_busy && !sync_pending && (fifo_cnt <= FILL_THRESHOLD[FIFO_AW:0]);

    assign arid    = 4'd0;
    assign araddr  = rd_addr;
    assign arlen   = BURST_LEN - 1;
    assign arsize  = 3'b010;  // 4 bytes
    assign arburst = 2'b01;   // INCR
    assign arlock  = 2'b00;
    assign arcache = 4'b0011;
    assign arprot  = 3'b000;
    assign arvalid = need_fill;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ar_busy <= 1'b0;
        end
        else begin
            if (arvalid && arready)
                ar_busy <= 1'b1;
            else if (rvalid && rready && rlast)
                ar_busy <= 1'b0;
        end
    end

    // 帧同步：frame_start 后暂停发新读请求，等旧 burst 结束再清 FIFO
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            sync_pending <= 1'b0;
        else if (frame_start)
            sync_pending <= 1'b1;
        else if (sync_pending && !ar_busy)
            sync_pending <= 1'b0;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_addr      <= FB_BASE;
            fb_base_cur  <= FB_BASE;
        end
        else if (!dma_en) begin
            fb_base_cur <= fb_base;
            rd_addr     <= fb_base;
        end
        else if (frame_start) begin
            fb_base_cur <= fb_base;
            rd_addr     <= fb_base;
        end
        else if (arvalid && arready) begin
            if (next_addr >= fb_limit)
                rd_addr <= fb_base_cur;
            else
                rd_addr <= next_addr;
        end
    end

    // ------------------------------------------------------------------ FIFO
    reg [31:0]        fifo_mem [0:FIFO_DEPTH-1];
    reg [FIFO_AW-1:0] wr_ptr;
    reg [FIFO_AW-1:0] rd_ptr;
    reg [FIFO_AW:0]   fifo_cnt;

    wire        fifo_empty = (fifo_cnt == 0);
    wire        fifo_full  = (fifo_cnt == FIFO_DEPTH);
    wire [31:0] fifo_dout  = fifo_mem[rd_ptr];

    // Pixel unpack state
    reg [31:0] pair_data;
    reg [1:0]  pair_cnt;   // 0/1/2 pixels remaining in pair_data

    wire do_write = rvalid && rready && !fifo_full && !sync_pending;
    wire do_pop   = !fifo_empty && ((pair_cnt == 2'd0) || (fb_rd_en && (pair_cnt == 2'd1)));

    assign rready  = !fifo_full;

    // Separate memory write process without async reset -> allows BRAM inference
    always @(posedge clk) begin
        if (do_write)
            fifo_mem[wr_ptr] <= rdata;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr   <= {FIFO_AW{1'b0}};
            rd_ptr   <= {FIFO_AW{1'b0}};
            fifo_cnt <= {FIFO_AW+1{1'b0}};
        end
        else if (frame_start) begin
            wr_ptr   <= {FIFO_AW{1'b0}};
            rd_ptr   <= {FIFO_AW{1'b0}};
            fifo_cnt <= {FIFO_AW+1{1'b0}};
        end
        else begin
            if (do_write)
                wr_ptr <= wr_ptr + 1'b1;
            if (do_pop)
                rd_ptr <= rd_ptr + 1'b1;
            fifo_cnt <= fifo_cnt + (do_write ? 1 : 0) - (do_pop ? 1 : 0);
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pair_data <= 32'd0;
            pair_cnt  <= 2'd0;
        end
        else if (frame_start) begin
            pair_data <= 32'd0;
            pair_cnt  <= 2'd0;
        end
        else begin
            if (do_pop)
                pair_data <= fifo_dout;

            if (fb_rd_en) begin
                if (pair_cnt == 2'd2)
                    pair_cnt <= 2'd1;
                else if (pair_cnt == 2'd1) begin
                    if (!fifo_empty)
                        pair_cnt <= 2'd2;
                    else
                        pair_cnt <= 2'd0;
                end
            end
            else if (pair_cnt == 2'd0 && !fifo_empty) begin
                pair_cnt <= 2'd2;
            end
        end
    end

    assign fb_data  = (pair_cnt == 2'd2) ? pair_data[15:0] : pair_data[31:16];
    assign fb_valid = (pair_cnt != 2'd0);

endmodule
