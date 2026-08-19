/*------------------------------------------------------------------------------
--------------------------------------------------------------------------------
 2D Blitter (RGB565 framebuffer) - standalone module
 - AXI4-Lite 风格从端口：CPU 配置寄存器
 - AXI4 主端口：读写 DDR3
 - 支持：
   0) FILL：用单一 RGB565 颜色填充矩形
   1) COPY：把源矩形复制到目标矩形（逐行，32bit 字，2 像素/字）
 - 约束：WIDTH 为偶数；源/目标地址 4 字节对齐；strides 为字节数
 - 寄存器：
   0x00 CTRL        bit0 START / bit1 OP(0=fill,1=copy) / bit2 IRQ_EN
   0x04 STATUS      bit0 BUSY / bit1 DONE(写1清) / bit2 ERR
   0x08 SRC_ADDR
   0x0C DST_ADDR
   0x10 SRC_STRIDE
   0x14 DST_STRIDE
   0x18 WIDTH
   0x1C HEIGHT
   0x20 COLOR
--------------------------------------------------------------------------------
------------------------------------------------------------------------------*/

`timescale 1ns/1ps

module blitter #(
    parameter [31:0] BURST_LEN = 16,
    parameter [31:0] FIFO_DEPTH = 32,
    parameter [31:0] FIFO_AW = 5,
    parameter [31:0] WFIFO_DEPTH = 8,
    parameter [31:0] WFIFO_AW = 3
) (
    input  wire        aclk,
    input  wire        aresetn,

    // ---------------- AXI4 slave (CPU config) ----------------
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
    input  wire [3 :0] s_wid,
    input  wire [31:0] s_wdata,
    input  wire [3 :0] s_wstrb,
    input  wire        s_wlast,
    input  wire        s_wvalid,
    output reg         s_wready,
    output wire [3 :0] s_bid,
    output wire [1 :0] s_bresp,
    output reg         s_bvalid,
    input  wire        s_bready,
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
    output wire [3 :0] s_rid,
    output reg  [31:0] s_rdata,
    output wire [1 :0] s_rresp,
    output reg         s_rlast,
    output reg         s_rvalid,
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
    output wire        m_awvalid,
    input  wire        m_awready,
    output wire [3 :0] m_wid,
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
    output wire        m_arvalid,
    input  wire        m_arready,
    input  wire [3 :0] m_rid,
    input  wire [31:0] m_rdata,
    input  wire [1 :0] m_rresp,
    input  wire        m_rlast,
    input  wire        m_rvalid,
    output wire        m_rready,

    output wire        irq
);

    // ------------------------------------------------------------------ regs
    reg [31:0] ctrl;
    wire [31:0] status;
    reg [31:0] src_addr;
    reg [31:0] dst_addr;
    reg [31:0] src_stride;
    reg [31:0] dst_stride;
    reg [31:0] width_px;
    reg [31:0] height;
    reg [31:0] color;

    wire irq_en    = ctrl[2];

    // ---------------- AXI slave state machine ----------------
    reg        busy;
    reg        write;
    reg        R_or_W;

    reg [7:0] w_beat_cnt;

    // AXI slave write-beat FIFO
    reg [3:0]  wfifo_idx  [0:WFIFO_DEPTH-1];
    reg [31:0] wfifo_data [0:WFIFO_DEPTH-1];
    reg [WFIFO_AW-1:0] wfifo_wr_ptr;
    reg [WFIFO_AW-1:0] wfifo_rd_ptr;
    reg [WFIFO_AW:0]   wfifo_cnt;
    wire wfifo_full  = (wfifo_cnt == WFIFO_DEPTH);
    wire wfifo_empty = (wfifo_cnt == 0);
    wire w_drain     = !wfifo_empty;
    wire [3:0]  wfifo_dout_idx  = wfifo_idx[wfifo_rd_ptr];
    wire [31:0] wfifo_dout_data = wfifo_data[wfifo_rd_ptr];
    wire push_w = w_beat && !wfifo_full;
    wire start_wr = w_drain && (wfifo_dout_idx == 4'd7) && wfifo_dout_data[0];

    wire ar_enter = s_arvalid & s_arready;
    wire r_retire = s_rvalid & s_rready & s_rlast;
    wire aw_enter = s_awvalid & s_awready;
    wire w_beat   = s_wvalid & s_wready;
    wire w_enter  = w_beat & s_wlast;
    wire b_retire = s_bvalid & s_bready;
    wire [3:0] w_reg_idx = buf_addr[5:2] + w_beat_cnt[3:0];

    assign s_arready = ~busy & (!R_or_W | !s_awvalid);
    assign s_awready = ~busy & ( R_or_W | !s_arvalid);

    always @(posedge aclk) begin
        if (!aresetn) busy <= 1'b0;
        else if (ar_enter | aw_enter) busy <= 1'b1;
        else if (r_retire | b_retire) busy <= 1'b0;
    end

    reg [3 :0] buf_id;
    reg [31:0] buf_addr;
    reg [7 :0] buf_len;
    reg [2 :0] buf_size;
    reg [1 :0] buf_burst;
    reg        buf_lock;
    reg [3 :0] buf_cache;
    reg [2 :0] buf_prot;

    always @(posedge aclk) begin
        if (!aresetn) begin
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
        if (!aresetn) write <= 1'b0;
        else if (aw_enter) write <= 1'b1;
        else if (ar_enter) write <= 1'b0;
    end

    always @(posedge aclk) begin
        if (!aresetn) s_wready <= 1'b0;
        else if (aw_enter) s_wready <= !wfifo_full;
        else if (w_enter) s_wready <= 1'b0;
        else s_wready <= !wfifo_full;
    end

    always @(posedge aclk) begin
        if (!aresetn) w_beat_cnt <= 8'd0;
        else if (aw_enter) w_beat_cnt <= 8'd0;
        else if (w_beat && !s_wlast) w_beat_cnt <= w_beat_cnt + 8'd1;
    end

    // Write-beat FIFO control: accept W beats until full, drain one per cycle.
    always @(posedge aclk) begin
        if (!aresetn) begin
            wfifo_wr_ptr <= {WFIFO_AW{1'b0}};
            wfifo_rd_ptr <= {WFIFO_AW{1'b0}};
            wfifo_cnt    <= {WFIFO_AW+1{1'b0}};
        end
        else begin
            if (push_w) begin
                wfifo_idx[wfifo_wr_ptr]  <= w_reg_idx;
                wfifo_data[wfifo_wr_ptr] <= s_wdata;
                wfifo_wr_ptr <= wfifo_wr_ptr + 1'b1;
            end
            if (w_drain) begin
                wfifo_rd_ptr <= wfifo_rd_ptr + 1'b1;
            end
            wfifo_cnt <= wfifo_cnt
                + (push_w ? 1 : 0)
                - (w_drain ? 1 : 0);
        end
    end

    // Register writes (drained from write FIFO)
    always @(posedge aclk) begin
        if (!aresetn) begin
            ctrl       <= 32'd0;
            src_addr   <= 32'd0;
            dst_addr   <= 32'd0;
            src_stride <= 32'd0;
            dst_stride <= 32'd0;
            width_px   <= 32'd0;
            height     <= 32'd0;
            color      <= 32'd0;
        end
        else if (w_drain) begin
            case (wfifo_dout_idx)
                4'd0: src_addr   <= wfifo_dout_data;
                4'd1: dst_addr   <= wfifo_dout_data;
                4'd2: src_stride <= wfifo_dout_data;
                4'd3: dst_stride <= wfifo_dout_data;
                4'd4: width_px   <= wfifo_dout_data;
                4'd5: height     <= wfifo_dout_data;
                4'd6: color      <= wfifo_dout_data;
                4'd7: ctrl       <= wfifo_dout_data;
                default: ;
            endcase
        end
    end

    // ---------------- Engine status / done ----------------
    reg        engine_busy;
    reg        done_flag;
    reg        err_flag;
    reg        done_pulse;
    reg        done_pulse_d;
    wire       engine_err;

    always @(posedge aclk) begin
        if (!aresetn) done_pulse_d <= 1'b0;
        else done_pulse_d <= done_pulse;
    end

    always @(posedge aclk) begin
        if (!aresetn) begin
            done_flag <= 1'b0;
            err_flag  <= 1'b0;
        end
        else if (w_drain && (wfifo_dout_idx == 4'd8)) begin
            if (wfifo_dout_data[1]) done_flag <= 1'b0;
            if (wfifo_dout_data[2]) err_flag  <= 1'b0;
        end
        else if (start_wr && !engine_busy) begin
            done_flag <= 1'b0;
            err_flag  <= 1'b0;
        end
        else begin
            if (done_pulse_d) done_flag <= 1'b1;
            if (engine_err) err_flag  <= 1'b1;
        end
    end

    assign status = {28'd0, err_flag, done_flag, engine_busy};

    // Read data
    wire [31:0] rdata_d =
        (buf_addr[5:2] == 4'd0) ? src_addr   :
        (buf_addr[5:2] == 4'd1) ? dst_addr   :
        (buf_addr[5:2] == 4'd2) ? src_stride :
        (buf_addr[5:2] == 4'd3) ? dst_stride :
        (buf_addr[5:2] == 4'd4) ? width_px   :
        (buf_addr[5:2] == 4'd5) ? height     :
        (buf_addr[5:2] == 4'd6) ? color      :
        (buf_addr[5:2] == 4'd7) ? ctrl       :
        (buf_addr[5:2] == 4'd8) ? status     : 32'd0;

    always @(posedge aclk) begin
        if (!aresetn) begin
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
        if (!aresetn) s_bvalid <= 1'b0;
        else if (w_enter) s_bvalid <= 1'b1;
        else if (b_retire) s_bvalid <= 1'b0;
    end

    assign s_rid   = buf_id;
    assign s_bid   = buf_id;
    assign s_bresp = 2'b00;
    assign s_rresp = 2'b00;

    // ------------------------------------------------------------------ engine
    localparam [31:0] BURST_BYTES = BURST_LEN * 4;

    reg [31:0] row;
    reg [31:0] col;
    reg [31:0] width_words;
    reg [31:0] cur_src;
    reg [31:0] cur_dst;
    reg [7:0]  burst_len;
    reg [7:0]  beat;

    reg [1:0] state;
    localparam S_IDLE        = 2'd0;
    localparam S_FILL_AW     = 2'd1;
    localparam S_FILL_WRITE  = 2'd2;
    localparam S_FILL_WAIT_B = 2'd3;
    localparam S_COPY_AR     = 2'd0; // reusing? Use separate 3-bit state for clarity
    // Use 3-bit state
    reg [3:0] fsm;
    localparam F_IDLE        = 4'd0;
    localparam F_FILL_AW     = 4'd1;
    localparam F_FILL_WRITE  = 4'd2;
    localparam F_FILL_WAIT_B = 4'd3;
    localparam F_COPY_AR     = 4'd4;
    localparam F_COPY_READ   = 4'd5;
    localparam F_COPY_AW     = 4'd6;
    localparam F_COPY_WRITE  = 4'd7;
    localparam F_COPY_WAIT_B = 4'd8;

    // AXI master control
    reg        aw_valid;
    reg [31:0] aw_addr;
    reg [7:0]  aw_len;
    reg        w_valid;
    reg [31:0] w_data;
    reg [3:0]  w_strb;
    reg        w_last;
    reg        b_ready;
    reg        ar_valid;
    reg [31:0] ar_addr;
    reg [7:0]  ar_len;
    reg        r_ready;

    wire [31:0] fill_word = {color[15:0], color[15:0]};

    assign m_awid    = 4'd0;
    assign m_awaddr  = aw_addr;
    assign m_awlen   = aw_len;
    assign m_awsize  = 3'b010;
    assign m_awburst = 2'b01;
    assign m_awlock  = 1'b0;
    assign m_awcache = 4'b0011;
    assign m_awprot  = 3'b000;
    assign m_awvalid = aw_valid;
    assign m_wid     = 4'd0;
    assign m_wdata   = w_data;
    assign m_wstrb   = w_strb;
    assign m_wlast   = w_last;
    assign m_wvalid  = w_valid;
    assign m_bready  = b_ready;
    assign m_arid    = 4'd0;
    assign m_araddr  = ar_addr;
    assign m_arlen   = ar_len;
    assign m_arsize  = 3'b010;
    assign m_arburst = 2'b01;
    assign m_arlock  = 1'b0;
    assign m_arcache = 4'b0011;
    assign m_arprot  = 3'b000;
    assign m_arvalid = ar_valid;
    assign m_rready  = r_ready;

    // Read FIFO
    reg [31:0] fifo_mem [0:FIFO_DEPTH-1];
    reg [FIFO_AW-1:0] fifo_wr_ptr;
    reg [FIFO_AW-1:0] fifo_rd_ptr;
    reg [FIFO_AW:0]   fifo_cnt;
    wire fifo_empty = (fifo_cnt == 0);
    wire fifo_full  = (fifo_cnt == FIFO_DEPTH);
    wire [31:0] fifo_dout = fifo_mem[fifo_rd_ptr];
    wire [FIFO_AW-1:0] fifo_rd_next = fifo_rd_ptr + 1'b1;
    wire [31:0] fifo_dout_next = fifo_mem[fifo_rd_next];

    always @(posedge aclk) begin
        if (!aresetn) begin
            fifo_wr_ptr <= {FIFO_AW{1'b0}};
            fifo_rd_ptr <= {FIFO_AW{1'b0}};
            fifo_cnt    <= {FIFO_AW+1{1'b0}};
        end
        else begin
            if (m_rvalid && m_rready && !fifo_full) begin
                fifo_mem[fifo_wr_ptr] <= m_rdata;
                fifo_wr_ptr <= fifo_wr_ptr + 1'b1;
            end
            if (w_valid && m_wready && !fifo_empty) begin
                fifo_rd_ptr <= fifo_rd_ptr + 1'b1;
            end
            fifo_cnt <= fifo_cnt
                + ((m_rvalid && m_rready && !fifo_full) ? 1 : 0)
                - ((w_valid && m_wready && !fifo_empty) ? 1 : 0);
        end
    end

    // Calculate remaining burst length
    wire [31:0] remain_words = width_words - col;
    wire [7:0] next_burst_len = (remain_words > BURST_LEN[31:0]) ? BURST_LEN[7:0]-8'd1 : remain_words[7:0] - 8'd1;

    always @(posedge aclk) begin
        if (!aresetn) begin
            fsm        <= F_IDLE;
            done_pulse <= 1'b0;
            engine_busy<= 1'b0;
            row        <= 32'd0;
            col        <= 32'd0;
            width_words<= 32'd0;
            cur_src    <= 32'd0;
            cur_dst    <= 32'd0;
            burst_len  <= 8'd0;
            beat       <= 8'd0;
            aw_valid   <= 1'b0;
            aw_addr    <= 32'd0;
            aw_len     <= 8'd0;
            w_valid    <= 1'b0;
            w_data     <= 32'd0;
            w_strb     <= 4'b0;
            w_last     <= 1'b0;
            b_ready    <= 1'b0;
            ar_valid   <= 1'b0;
            ar_addr    <= 32'd0;
            ar_len     <= 8'd0;
            r_ready    <= 1'b0;
        end
        else begin
            // default deassert single-cycle
            done_pulse <= 1'b0;
            aw_valid <= 1'b0;
            w_valid  <= 1'b0;
            w_last   <= 1'b0;
            b_ready  <= 1'b0;
            ar_valid <= 1'b0;
            r_ready  <= 1'b0;

            case (fsm)
                F_IDLE: begin
                    if (start_wr && !engine_busy) begin
                        width_words <= width_px >> 1;
                        row         <= 32'd0;
                        col         <= 32'd0;
                        cur_src     <= src_addr;
                        cur_dst     <= dst_addr;
                        engine_busy <= 1'b1;
                        fsm         <= wfifo_dout_data[1] ? F_COPY_AR : F_FILL_AW;
                    end
                end

                // ---------------- FILL ----------------
                F_FILL_AW: begin
                    aw_valid <= 1'b1;
                    aw_addr  <= cur_dst + (col << 2);
                    aw_len   <= next_burst_len;
                    burst_len<= next_burst_len;
                    beat     <= 8'd0;
                    if (aw_valid && m_awready) begin
                        aw_valid <= 1'b0;
                        w_valid  <= 1'b1;
                        w_data   <= fill_word;
                        w_strb   <= 4'b1111;
                        w_last   <= (next_burst_len == 8'd0);
                        fsm      <= F_FILL_WRITE;
                    end
                end

                F_FILL_WRITE: begin
                    w_valid <= 1'b1;
                    if (w_valid && m_wready) begin
                        if (w_last) begin
                            w_valid <= 1'b0;
                            w_last  <= 1'b0;
                            b_ready <= 1'b1;
                            fsm     <= F_FILL_WAIT_B;
                        end
                        else begin
                            beat   <= beat + 8'd1;
                            w_data <= fill_word;
                            w_last <= (beat + 8'd1 == burst_len);
                        end
                    end
                end

                F_FILL_WAIT_B: begin
                    b_ready <= 1'b1;
                    if (m_bvalid && b_ready) begin
                        b_ready <= 1'b0;
                        col <= col + ({24'd0, burst_len} + 32'd1);
                        if (col + ({24'd0, burst_len} + 32'd1) >= width_words) begin
                            col <= 32'd0;
                            if (row + 32'd1 >= height) begin
                                fsm         <= F_IDLE;
                                engine_busy <= 1'b0;
                                done_pulse  <= 1'b1;
                            end
                            else begin
                                row     <= row + 32'd1;
                                cur_dst <= cur_dst + dst_stride;
                                fsm     <= F_FILL_AW;
                            end
                        end
                        else begin
                            fsm     <= F_FILL_AW;
                        end
                    end
                end

                // ---------------- COPY ----------------
                F_COPY_AR: begin
                    ar_valid <= 1'b1;
                    ar_addr  <= cur_src + (col << 2);
                    ar_len   <= next_burst_len;
                    burst_len<= next_burst_len;
                    beat     <= 8'd0;
                    if (ar_valid && m_arready) begin
                        ar_valid <= 1'b0;
                        r_ready  <= 1'b1;
                        fsm      <= F_COPY_READ;
                    end
                end

                F_COPY_READ: begin
                    r_ready <= 1'b1;
                    if (m_rvalid && m_rready) begin
                        if (m_rlast) begin
                            r_ready <= 1'b0;
                            fsm     <= F_COPY_AW;
                        end
                    end
                end

                F_COPY_AW: begin
                    if (fifo_cnt >= ({24'd0, burst_len} + 32'd1)) begin
                        aw_valid <= 1'b1;
                        aw_addr  <= cur_dst + (col << 2);
                        aw_len   <= burst_len;
                        beat     <= 8'd0;
                        if (aw_valid && m_awready) begin
                            aw_valid <= 1'b0;
                            w_valid  <= 1'b1;
                            w_data   <= fifo_dout;
                            w_strb   <= 4'b1111;
                            w_last   <= (burst_len == 8'd0);
                            fsm      <= F_COPY_WRITE;
                        end
                    end
                end

                F_COPY_WRITE: begin
                    w_valid <= 1'b1;
                    if (w_valid && m_wready) begin
                        if (w_last) begin
                            w_valid <= 1'b0;
                            b_ready <= 1'b1;
                            fsm     <= F_COPY_WAIT_B;
                        end
                        else begin
                            beat   <= beat + 8'd1;
                            w_data <= fifo_dout_next;
                            w_last <= (beat + 8'd1 == burst_len);
                        end
                    end
                end

                F_COPY_WAIT_B: begin
                    b_ready <= 1'b1;
                    if (m_bvalid && b_ready) begin
                        b_ready <= 1'b0;
                        col <= col + ({24'd0, burst_len} + 32'd1);
                        if (col + ({24'd0, burst_len} + 32'd1) >= width_words) begin
                            col <= 32'd0;
                            if (row + 32'd1 >= height) begin
                                fsm         <= F_IDLE;
                                engine_busy <= 1'b0;
                                done_pulse  <= 1'b1;
                            end
                            else begin
                                row     <= row + 32'd1;
                                cur_src <= cur_src + src_stride;
                                cur_dst <= cur_dst + dst_stride;
                                fsm     <= F_COPY_AR;
                            end
                        end
                        else begin
                            fsm     <= F_COPY_AR;
                        end
                    end
                end
            endcase
        end
    end

    assign engine_err = 1'b0;

    assign irq = irq_en && done_flag;

endmodule
