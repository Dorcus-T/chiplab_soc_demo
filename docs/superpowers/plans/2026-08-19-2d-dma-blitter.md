# 2D DMA Blitter Integration Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the current custom Blitter with the `atfox272/dma` 2D DMA controller, adapted to the existing LoongArch SoC RGB565 framebuffer, and verify COPY and FILL on FPGA.

**Architecture:** Vendor `atfox272/dma` + `atfox272/hdl-common`, wrap it as a 32-bit AXI4 2D DMA, reuse the existing `0x1fea0000` MMIO window and `axi_interconnect_0` S04 master port, and implement FILL initially by 2D-copying a pre-filled source line (`SRC_STRIDE=0`). Also harden the async S04 port (FIFO + register slice) to avoid the previous burst loss.

**Tech Stack:** SystemVerilog / Verilog, Vivado 2023.2, Icarus Verilog (sim), U-Boot (on-board tests).

**Spec:** See `doc/HANDOFF_VGA_DOOM.md` and `tmp/HANDOFF_VGA_DOOM_Phase4.md` for the existing VGA/Blitter status.

## Global Constraints

- Physical addresses on AXI; CPU uses uncached aliases (`0x9fea...` for MMIO, `0x86000000` for framebuffer).
- Framebuffer: RGB565, 640×480, stride = 1280 bytes = 320 × 32-bit words.
- DMA data path must be 32-bit (`ATX_SRC_DATA_W=32`, `ATX_DST_DATA_W=32`) to match MIG/interconnect.
- DMA master AXI size is not exposed by the core; wrapper must drive `m_awsize=3'b010`, `m_arsize=3'b010`, `m_wstrb=4'b1111`, and constant cache/prot/qos/lock signals.
- Known upstream limitation: `atfox272/dma` does not yet split AXI bursts at 4KB boundaries; on-board tests must use addresses/widths that do not cross 4KB.
- Do not claim success until on-board readback confirms FILL and COPY.

---

### Task 1: Vendor `atfox272/dma` and `hdl-common`

**Files:**
- Create: `<CHIPLAB>/IP/2d_dma/` (directory)
- Create: `<CHIPLAB>/IP/2d_dma/dma/` (from upstream)
- Create: `<CHIPLAB>/IP/2d_dma/hdl-common/` (from upstream)

**Interfaces:**
- Produces: RTL sources under `IP/2d_dma/dma/axi_dma/rtl` and `IP/2d_dma/hdl-common`, including `axi_dma.sv`, `adma_*.sv`, and `axi4_ctrl.v`.

- [ ] **Step 1: Clone the upstream DMA repository recursively**

```bash
cd /c/Users/16622.DESKTOP-5S661OC/.claude/tmp/chiplab
mkdir -p IP/2d_dma
git clone --recursive https://github.com/atfox272/dma.git IP/2d_dma/dma
```

If submodules are not fetched:

```bash
cd IP/2d_dma/dma
git submodule update --init --recursive
```

- [ ] **Step 2: Copy/symlink the `hdl-common` submodule to a stable path**

The submodule is referenced by `axi_dma/rtl/common`; keep it as a real directory so Vivado file collection can include it:

```bash
cd /c/Users/16622.DESKTOP-5S661OC/.claude/tmp/chiplab/IP/2d_dma/dma
ls axi_dma/rtl/common   # should point to ../../hdl-common or be a directory
```

If it is an empty gitlink, clone it explicitly:

```bash
cd /c/Users/16622.DESKTOP-5S661OC/.claude/tmp/chiplab/IP/2d_dma
git clone https://github.com/atfox272/hdl-common.git hdl-common
```

- [ ] **Step 3: Verify the key files exist**

```bash
ls IP/2d_dma/dma/axi_dma/rtl/axi_dma.sv
ls IP/2d_dma/hdl-common/adapter/axi/axi4_ctrl.v
```

Expected: both files exist.

- [ ] **Step 4: Record the vendored version**

Append to `<CHIPLAB>/IP/2d_dma/README.md`:

```markdown
# Vendored 2D DMA
- Upstream: https://github.com/atfox272/dma
- Commit: <fill in actual commit SHA after clone>
- License: see upstream repo
- Local path: dma/ + hdl-common/
```

- [ ] **Step 5: Commit**

```bash
git add IP/2d_dma
git commit -m "vendor: add atfox272 2D DMA and hdl-common"
```

---

### Task 2: Create `axi_dma_wrapper.v`

**Files:**
- Create: `<CHIPLAB>/IP/2d_dma/axi_dma_wrapper.v`

**Interfaces:**
- Consumes: `axi_dma` from Task 1.
- Produces: a Verilog-2001-friendly wrapper with port names matching the existing `blt_s_*` / `blt_m_*` wires in `soc_top.v`.

- [ ] **Step 1: Write the wrapper**

```verilog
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
    wire [3:0] s_tid_i    = 4'b0;
    wire [1:0] s_tdest_i  = 2'b0;
    wire [31:0] s_tdata_i = 32'b0;
    wire [3:0] s_tkeep_i  = 4'b0;
    wire [3:0] s_tstrb_i  = 4'b0;
    wire       s_tlast_i  = 1'b0;
    wire       s_tvalid_i = 1'b0;
    wire       s_tready_o;
    wire [3:0] m_tid_o;
    wire [1:0] m_tdest_o;
    wire [31:0] m_tdata_o;
    wire [3:0] m_tkeep_o;
    wire [3:0] m_tstrb_o;
    wire       m_tlast_o;
    wire       m_tvalid_o;
    wire       m_tready_i = 1'b0;

    axi_dma #(
        .DMA_BASE_ADDR    (32'h1fea_0000),
        .DMA_CHN_NUM      (1),
        .DMA_LENGTH_W     (16),
        .DMA_DESC_DEPTH   (1),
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
        .ATX_INTL_DEPTH   (4)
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
```

- [ ] **Step 2: Lint with iverilog (optional but fast)**

```bash
cd /c/Users/16622.DESKTOP-5S661OC/.claude/tmp/chiplab
iverilog -g2012 -s axi_dma_wrapper -o /tmp/wrapper.out \
  IP/2d_dma/axi_dma_wrapper.v \
  IP/2d_dma/dma/axi_dma/rtl/*.sv \
  IP/2d_dma/hdl-common/adapter/axi/axi4_ctrl.v \
  IP/2d_dma/hdl-common/**/*.v
```

Expected: no fatal syntax errors (missing `hdl-common` files may appear; add them in Task 5 via wildcard collection).

- [ ] **Step 3: Commit**

```bash
git add IP/2d_dma/axi_dma_wrapper.v
git commit -m "feat: add axi_dma_wrapper for 32-bit 2D DMA"
```

---

### Task 3: Integrate wrapper into `soc_top.v`

**Files:**
- Modify: `<CHIPLAB>/chip/soc_demo/loongson/soc_top.v` (replace Blitter instantiation around lines 1512-1591)

**Interfaces:**
- Consumes: `axi_dma_wrapper` from Task 2.
- Produces: DMA config slave on existing `blt_s_*` wires; DMA master on existing `blt_m_*` wires; `blt_irq` becomes DMA irq.

- [ ] **Step 1: Replace the `blitter BLITTER` instance**

Remove:

```verilog
//Blitter
blitter BLITTER (
    .aclk        (aclk           ),
    .aresetn     (aresetn        ),
    ...
);
```

Replace with:

```verilog
// 2D DMA Blitter (atfox272/dma)
axi_dma_wrapper AXI_DMA_BLITTER (
    .aclk        (aclk           ),
    .aresetn     (aresetn        ),

    .s_awid      (blt_s_awid     ),
    .s_awaddr    (blt_s_awaddr   ),
    .s_awlen     (blt_s_awlen    ),
    .s_awburst   (blt_s_awburst  ),
    .s_awvalid   (blt_s_awvalid  ),
    .s_awready   (blt_s_awready  ),
    .s_wdata     (blt_s_wdata    ),
    .s_wlast     (blt_s_wlast    ),
    .s_wvalid    (blt_s_wvalid   ),
    .s_wready    (blt_s_wready   ),
    .s_bid       (blt_s_bid      ),
    .s_bresp     (blt_s_bresp    ),
    .s_bvalid    (blt_s_bvalid   ),
    .s_bready    (blt_s_bready   ),
    .s_arid      (blt_s_arid     ),
    .s_araddr    (blt_s_araddr   ),
    .s_arlen     (blt_s_arlen    ),
    .s_arburst   (blt_s_arburst  ),
    .s_arvalid   (blt_s_arvalid  ),
    .s_arready   (blt_s_arready  ),
    .s_rid       (blt_s_rid      ),
    .s_rdata     (blt_s_rdata    ),
    .s_rresp     (blt_s_rresp    ),
    .s_rlast     (blt_s_rlast    ),
    .s_rvalid    (blt_s_rvalid   ),
    .s_rready    (blt_s_rready   ),

    .m_awid      (blt_m_awid     ),
    .m_awaddr    (blt_m_awaddr   ),
    .m_awlen     (blt_m_awlen    ),
    .m_awsize    (blt_m_awsize   ),
    .m_awburst   (blt_m_awburst  ),
    .m_awlock    (blt_m_awlock   ),
    .m_awcache   (blt_m_awcache  ),
    .m_awprot    (blt_m_awprot   ),
    .m_awqos     (               ),
    .m_awvalid   (blt_m_awvalid  ),
    .m_awready   (blt_m_awready  ),
    .m_wdata     (blt_m_wdata    ),
    .m_wstrb     (blt_m_wstrb    ),
    .m_wlast     (blt_m_wlast    ),
    .m_wvalid    (blt_m_wvalid   ),
    .m_wready    (blt_m_wready   ),
    .m_bid       (blt_m_bid      ),
    .m_bresp     (blt_m_bresp    ),
    .m_bvalid    (blt_m_bvalid   ),
    .m_bready    (blt_m_bready   ),
    .m_arid      (blt_m_arid     ),
    .m_araddr    (blt_m_araddr   ),
    .m_arlen     (blt_m_arlen    ),
    .m_arsize    (blt_m_arsize   ),
    .m_arburst   (blt_m_arburst  ),
    .m_arlock    (blt_m_arlock   ),
    .m_arcache   (blt_m_arcache  ),
    .m_arprot    (blt_m_arprot   ),
    .m_arqos     (               ),
    .m_arvalid   (blt_m_arvalid  ),
    .m_arready   (blt_m_arready  ),
    .m_rid       (blt_m_rid      ),
    .m_rdata     (blt_m_rdata    ),
    .m_rresp     (blt_m_rresp    ),
    .m_rlast     (blt_m_rlast    ),
    .m_rvalid    (blt_m_rvalid   ),
    .m_rready    (blt_m_rready   ),

    .irq         (blt_irq        ),
    .trap        (               )
);
```

- [ ] **Step 2: Add missing `blt_m_awsize/arsize/wstrb/qos` wire declarations**

In the wire declaration area near `blt_m_*` (around lines 418-453), add:

```verilog
wire [2:0]  blt_m_awsize;
wire [2:0]  blt_m_arsize;
wire [3:0]  blt_m_wstrb;
wire [3:0]  blt_m_awqos;
wire [3:0]  blt_m_arqos;
```

If `blt_m_awsize`/`blt_m_arsize`/`blt_m_wstrb` already exist from the old Blitter, keep them and only add `blt_m_awqos`/`blt_m_arqos`.

- [ ] **Step 3: Connect the new signals to `axi_interconnect_0` S04**

In the `axi_interconnect_0 mig_axi_interconnect` instantiation (around lines 2067-2104), add/update:

```verilog
.S04_AXI_AWSIZE      (blt_m_awsize        ),
.S04_AXI_AWQOS       (blt_m_awqos         ),
.S04_AXI_WSTRB       (blt_m_wstrb         ),
.S04_AXI_ARSIZE      (blt_m_arsize        ),
.S04_AXI_ARQOS       (blt_m_arqos         ),
```

The existing `S04_AXI_AWLOCK`, `AWCACHE`, `AWPROT`, `ARCACHE`, `ARPROT` connections stay as-is.

- [ ] **Step 4: Lint the modified top with iverilog (syntax only, blackbox IP may be missing)**

```bash
cd /c/Users/16622.DESKTOP-5S661OC/.claude/tmp/chiplab
iverilog -g2012 -s soc_top -o /tmp/top_lint.out \
  chip/soc_demo/loongson/soc_top.v \
  IP/2d_dma/axi_dma_wrapper.v \
  IP/2d_dma/dma/axi_dma/rtl/*.sv \
  IP/2d_dma/hdl-common/**/*.v
```

Expected: no syntax errors in the edited regions (missing Xilinx IP modules are expected and can be ignored with `-g2012` if they are stubs).

- [ ] **Step 5: Commit**

```bash
git add chip/soc_demo/loongson/soc_top.v
git commit -m "feat: integrate 2D DMA wrapper into SoC top"
```

---

### Task 4: Harden `axi_interconnect_0` S04 async port

**Files:**
- Modify: `<CHIPLAB>/IP/xilinx_ip/2023.2/axi_interconnect_0/axi_interconnect_0.xci`

**Interfaces:**
- Consumes: no RTL interface change; affects generated interconnect netlist.

- [ ] **Step 1: Edit the XCI JSON values for S04**

In `axi_interconnect_0.xci`, change:

```json
"S04_AXI_WRITE_FIFO_DEPTH": [ { "value": "0", ... } ],
"S04_AXI_READ_FIFO_DEPTH":  [ { "value": "0", ... } ],
"S04_AXI_REGISTER":         [ { "value": "0", ... } ]
```

to:

```json
"S04_AXI_WRITE_FIFO_DEPTH": [ { "value": "16", ... } ],
"S04_AXI_READ_FIFO_DEPTH":  [ { "value": "16", ... } ],
"S04_AXI_REGISTER":         [ { "value": "1", ... } ]
```

Do this with a script or careful text replacement; keep the rest of the JSON valid.

- [ ] **Step 2: Regenerate the IP during build**

The build Tcl in Task 5 will run:

```tcl
upgrade_ip [get_ips axi_interconnect_0]
reset_target all [get_ips axi_interconnect_0]
generate_target all [get_ips axi_interconnect_0]
synth_ip [get_ips axi_interconnect_0]
```

- [ ] **Step 3: Commit**

```bash
git add IP/xilinx_ip/2023.2/axi_interconnect_0/axi_interconnect_0.xci
git commit -m "fix: add FIFO/register to async S04 interconnect port"
```

---

### Task 5: Add sources to Vivado project and build bitstream

**Files:**
- Create: `<CHIPLAB>/tmp/run_dma_build.tcl`
- Modify: `<CHIPLAB>/fpga/loongson/2023.2/system_run.xpr` (via Tcl)

**Interfaces:**
- Consumes: all RTL from Task 1-4.
- Produces: `system_run.runs/impl_1/soc_top.bit`.

- [ ] **Step 1: Create the build Tcl script**

Base it on the existing `tmp/run_blitter_build.tcl`:

```tcl
# run_dma_build.tcl
set proj_dir "C:/Users/16622.DESKTOP-5S661OC/.claude/tmp/chiplab/fpga/loongson/2023.2"
set src_dir  "C:/Users/16622.DESKTOP-5S661OC/.claude/tmp/chiplab"

open_project $proj_dir/system_run.xpr

# Remove old blitter source (optional; keep if harmless)
# remove_files -quiet [get_files */blitter.v]

# Add 2D DMA RTL
set dma_rtl [glob -nocomplain $src_dir/IP/2d_dma/dma/axi_dma/rtl/*.sv]
set common_rtl [list]
foreach f [glob -nocomplain $src_dir/IP/2d_dma/hdl-common/**/*.v] {
    lappend common_rtl $f
}
add_files -norecurse -quiet {*}$dma_rtl {*}$common_rtl $src_dir/IP/2d_dma/axi_dma_wrapper.v

# Harden interconnect S04
upgrade_ip [get_ips axi_interconnect_0]
reset_target all [get_ips axi_interconnect_0]
generate_target all [get_ips axi_interconnect_0]
synth_ip [get_ips axi_interconnect_0]

# Build
launch_runs synth_1 -jobs 8
wait_on_run synth_1
launch_runs impl_1 -to_step write_bitstream -jobs 8
wait_on_run impl_1

puts "DMA_BITSTREAM_OK"
```

- [ ] **Step 2: Run the build**

```powershell
cd C:\Users\16622.DESKTOP-5S661OC\.claude\tmp\chiplab
E:\Xilinx\Vivado\2023.2\bin\vivado.bat -mode batch -source tmp/run_dma_build.tcl
```

Expected: script prints `DMA_BITSTREAM_OK`; bitstream at:

```
fpga/loongson/2023.2/system_run.runs/impl_1/soc_top.bit
```

- [ ] **Step 3: Verify timing summary**

Open the implemented timing report and confirm `WNS >= 0` and `TNS = 0` before on-board testing.

- [ ] **Step 4: Commit**

```bash
git add tmp/run_dma_build.tcl fpga/loongson/2023.2/system_run.xpr
git commit -m "build: add 2D DMA build flow and bitstream"
```

---

### Task 6: Simulation testbench for the wrapper

**Files:**
- Create: `<CHIPLAB>/tmp/axi_dma_wrapper_tb.v`

**Interfaces:**
- Consumes: `axi_dma_wrapper` from Task 2.
- Produces: a self-checking test for 2D COPY (and FILL-by-source-line) using a simple 32-bit AXI memory model.

- [ ] **Step 1: Create the testbench by copying and adapting `tmp/blitter_tb.v`**

Copy the existing testbench:

```bash
cp tmp/blitter_tb.v tmp/axi_dma_wrapper_tb.v
```

Then replace the DUT instantiation block (currently lines 86-115) with:

```verilog
    axi_dma_wrapper dut (
        .aclk(aclk), .aresetn(aresetn),
        .s_awid(s_awid), .s_awaddr(s_awaddr), .s_awlen(s_awlen), .s_awburst(s_awburst),
        .s_awvalid(s_awvalid), .s_awready(s_awready),
        .s_wdata(s_wdata), .s_wlast(s_wlast), .s_wvalid(s_wvalid), .s_wready(s_wready),
        .s_bid(s_bid), .s_bresp(s_bresp), .s_bvalid(s_bvalid), .s_bready(s_bready),
        .s_arid(s_arid), .s_araddr(s_araddr), .s_arlen(s_arlen), .s_arburst(s_arburst),
        .s_arvalid(s_arvalid), .s_arready(s_arready),
        .s_rid(s_rid), .s_rdata(s_rdata), .s_rresp(s_rresp), .s_rlast(s_rlast),
        .s_rvalid(s_rvalid), .s_rready(s_rready),
        .m_awid(m_awid), .m_awaddr(m_awaddr), .m_awlen(m_awlen), .m_awsize(m_awsize),
        .m_awburst(m_awburst), .m_awlock(m_awlock), .m_awcache(m_awcache), .m_awprot(m_awprot),
        .m_awqos(m_awqos), .m_awvalid(m_awvalid), .m_awready(m_awready),
        .m_wdata(m_wdata), .m_wstrb(m_wstrb), .m_wlast(m_wlast), .m_wvalid(m_wvalid),
        .m_wready(m_wready), .m_bid(m_bid), .m_bresp(m_bresp), .m_bvalid(m_bvalid),
        .m_bready(m_bready),
        .m_arid(m_arid), .m_araddr(m_araddr), .m_arlen(m_arlen), .m_arsize(m_arsize),
        .m_arburst(m_arburst), .m_arlock(m_arlock), .m_arcache(m_arcache), .m_arprot(m_arprot),
        .m_arqos(m_arqos), .m_arvalid(m_arvalid), .m_arready(m_arready),
        .m_rid(m_rid), .m_rdata(m_rdata), .m_rresp(m_rresp), .m_rlast(m_rlast),
        .m_rvalid(m_rvalid), .m_rready(m_rready),
        .irq(irq), .trap(trap)
    );
```

Add the missing signal declarations to the testbench (near the existing `m_awsize`/`m_arsize` declarations):

```verilog
    wire [3:0] m_awqos;
    wire [3:0] m_arqos;
    wire       trap;
```

Keep the AXI memory model and `write_reg`/`read_reg` tasks from `tmp/blitter_tb.v`.

Replace the whole `initial begin ... end` test block (lines 261-369) with:

```verilog
    integer errors = 0;
    reg [31:0] rd;
    reg [31:0] status;
    integer timeout;

    initial begin
        s_awid=0; s_awaddr=0; s_awlen=0; s_awsize=0; s_awburst=0; s_awlock=0; s_awcache=0; s_awprot=0; s_awvalid=0;
        s_wid=0; s_wdata=0; s_wstrb=0; s_wlast=0; s_wvalid=0;
        s_arid=0; s_araddr=0; s_arlen=0; s_arsize=0; s_arburst=0; s_arlock=0; s_arcache=0; s_arprot=0; s_arvalid=0;
        s_bready=1'b1; s_rready=1'b1;

        aresetn = 1'b0;
        repeat (5) @(posedge aclk);
        aresetn = 1'b1;
        repeat (2) @(posedge aclk);

        // Enable DMA and channel 0
        write_reg(32'h1fea0000, 32'h00000001); // DMA_CONTROL
        write_reg(32'h1fea0001, 32'h00000001); // CHN_CONTROL
        write_reg(32'h1fea0002, 32'h00000001); // CHN_FLAGS = 2D
        write_reg(32'h1fea0004, 32'h00000001); // CHN_ARBIT_RATE
        write_reg(32'h1fea0005, 32'h00000000); // ATX_ID
        write_reg(32'h1fea0006, 32'h00000001); // ATX_SRC_BURST = INCR
        write_reg(32'h1fea0007, 32'h00000001); // ATX_DST_BURST = INCR
        write_reg(32'h1fea0008, 32'h0000000f); // ATX_WD_PER_BURST = 15

        // 2D COPY: SRC 0x06001000 -> DST 0x06002000, 32 words x 2 rows, stride 320
        write_reg(32'h1fea0009, 32'h06001000); // SRC_ADDR
        write_reg(32'h1fea000a, 32'h06002000); // DST_ADDR
        write_reg(32'h1fea000b, 32'h0000001f); // TRANSFER_X_LEN = 31
        write_reg(32'h1fea000c, 32'h00000001); // TRANSFER_Y_LEN = 1
        write_reg(32'h1fea000d, 32'h00000140); // SRC_STRIDE = 320
        write_reg(32'h1fea000e, 32'h00000140); // DST_STRIDE = 320
        write_reg(32'h1fea1000, 32'h00000001); // TRANSFER_SUBMIT

        timeout = 0;
        do begin
            @(posedge aclk);
            read_reg(32'h1fea2002, status);
            timeout = timeout + 1;
        end while (!(status[0]) && timeout < 5000);
        if (!(status[0])) begin
            $display("FAIL: copy timeout status=%08h", status);
            errors = errors + 1;
        end

        // Check: mem[0x400..0x41f] copied to mem[0x800..0x81f], row1 to 0x940
        if (mem[32'h800] !== mem[32'h400]) begin
            $display("FAIL: copy mem[800]=%08h exp %08h", mem[32'h800], mem[32'h400]);
            errors = errors + 1;
        end
        if (mem[32'h81F] !== mem[32'h41F]) begin
            $display("FAIL: copy mem[81F]=%08h exp %08h", mem[32'h81F], mem[32'h41F]);
            errors = errors + 1;
        end
        if (mem[32'h940] !== mem[32'h540]) begin
            $display("FAIL: copy row1 mem[940]=%08h exp %08h", mem[32'h940], mem[32'h540]);
            errors = errors + 1;
        end

        // FILL via source-line: SRC_STRIDE=0
        // Pre-fill source line at mem[0xC00..0xC1F] with red (two RGB565 pixels per word)
        for (integer i = 0; i < 32; i = i + 1)
            mem[32'hC00 + i] = 32'hF800F800;

        write_reg(32'h1fea0009, 32'h06003000); // SRC_ADDR = mem index 0xC00
        write_reg(32'h1fea000a, 32'h06004000); // DST_ADDR = mem index 0x1000
        write_reg(32'h1fea000b, 32'h0000001f); // TRANSFER_X_LEN = 31
        write_reg(32'h1fea000c, 32'h00000001); // TRANSFER_Y_LEN = 1
        write_reg(32'h1fea000d, 32'h00000000); // SRC_STRIDE = 0
        write_reg(32'h1fea000e, 32'h00000140); // DST_STRIDE = 320
        write_reg(32'h1fea1000, 32'h00000001); // TRANSFER_SUBMIT

        timeout = 0;
        do begin
            @(posedge aclk);
            read_reg(32'h1fea2002, status);
            timeout = timeout + 1;
        end while (!(status[0]) && timeout < 5000);
        if (!(status[0])) begin
            $display("FAIL: fill timeout status=%08h", status);
            errors = errors + 1;
        end

        if (mem[32'h1000] !== 32'hF800F800) begin
            $display("FAIL: fill mem[1000]=%08h exp F800F800", mem[32'h1000]);
            errors = errors + 1;
        end
        if (mem[32'h101F] !== 32'hF800F800) begin
            $display("FAIL: fill mem[101F]=%08h exp F800F800", mem[32'h101F]);
            errors = errors + 1;
        end
        if (mem[32'h1140] !== 32'hF800F800) begin
            $display("FAIL: fill row1 mem[1140]=%08h exp F800F800", mem[32'h1140]);
            errors = errors + 1;
        end

        if (errors == 0)
            $display("PASS: 2D DMA copy+fill ok");
        else
            $display("FAIL: %0d errors", errors);
        $finish;
    end
```

Note: the memory model in `tmp/blitter_tb.v` maps `0x06000000` to `mem[0]`; the source/dest addresses above are chosen to match that model.

- [ ] **Step 2: Run the testbench with iverilog**

```bash
cd /c/Users/16622.DESKTOP-5S661OC/.claude/tmp/chiplab
iverilog -g2012 -s axi_dma_wrapper_tb -o /tmp/dma_tb.out \
  tmp/axi_dma_wrapper_tb.v \
  IP/2d_dma/axi_dma_wrapper.v \
  IP/2d_dma/dma/axi_dma/rtl/*.sv \
  IP/2d_dma/hdl-common/**/*.v
vvp /tmp/dma_tb.out
```

Expected: `PASS` and no memory mismatches.

- [ ] **Step 3: Commit**

```bash
git add tmp/axi_dma_wrapper_tb.v
git commit -m "test: add 2D DMA wrapper simulation"
```

---

### Task 7: U-Boot on-board verification

**Files:**
- Create: `<CHIPLAB>/tmp/dma_uboot_cmds.txt`

**Interfaces:**
- Consumes: bitstream from Task 5, register map from Task 6.
- Produces: on-board proof of COPY and FILL.

- [ ] **Step 1: Write the verification command file**

```text
# 2D DMA Blitter 上板验证命令
# 物理寄存器基址 0x1fea0000 -> uncached 0x9fea0000

# ---------- 0. 进入 VGA framebuffer 模式 ----------
mw.l 0x9fe90000 0x06000000
mw.l 0x9fe90004 0x00000500
mw.l 0x9fe90008 0x00000001

# ---------- 1. 蓝底 ----------
mw.l 0x86000000 0x001f001f 0x1000

# ---------- 2. 使能 DMA + 通道0 ----------
mw.l 0x9fea0000 0x00000001   # DMA_CONTROL
mw.l 0x9fea0001 0x00000001   # CHN_CONTROL
mw.l 0x9fea0002 0x00000001   # CHN_FLAGS = 2D
mw.l 0x9fea0004 0x00000001   # CHN_ARBIT_RATE != 0
mw.l 0x9fea0005 0x00000000   # ATX_ID
mw.l 0x9fea0006 0x00000001   # ATX_SRC_BURST = INCR
mw.l 0x9fea0007 0x00000001   # ATX_DST_BURST = INCR
mw.l 0x9fea0008 0x0000000f   # ATX_WD_PER_BURST = 15 (16 words)

# ---------- 3. COPY: 左上角 64x2 复制到 (100,100) ----------
# 源 0x06000000, 目标 0x0601F4C8, 行宽 32 words, 2 行, stride 320 words
mw.l 0x9fea0009 0x06000000   # SRC_ADDR
mw.l 0x9fea000a 0x0601f4c8   # DST_ADDR
mw.l 0x9fea000b 0x0000001f   # TRANSFER_X_LEN = 31 (32 words)
mw.l 0x9fea000c 0x00000001   # TRANSFER_Y_LEN = 1 (2 rows)
mw.l 0x9fea000d 0x00000140   # SRC_STRIDE = 320 words
mw.l 0x9fea000e 0x00000140   # DST_STRIDE = 320 words
mw.l 0x9fea1000 0x00000001   # TRANSFER_SUBMIT
# 轮询 DONE (bit0 of TRANSFER_DONE @ 0x9fea2002)
md.l 0x9fea2002 1
# 读回目标
md.l 0x8601f4c8 8

# ---------- 4. FILL: 用源行填充 64x2 红色矩形 ----------
# 先准备一行红色源数据到 0x060F0000 (32 words = 64 px, 每 word 两个 RGB565 红像素)
mw.l 0x860f0000 0xf800f800 0x20
# 源地址 = 0x060F0000, 源 stride = 0, 目标 stride = 320
mw.l 0x9fea0009 0x060f0000   # SRC_ADDR
mw.l 0x9fea000a 0x06020000   # DST_ADDR = (0,128) 附近
mw.l 0x9fea000b 0x0000001f   # TRANSFER_X_LEN = 31
mw.l 0x9fea000c 0x00000001   # TRANSFER_Y_LEN = 1
mw.l 0x9fea000d 0x00000000   # SRC_STRIDE = 0 -> 每行读同一行
mw.l 0x9fea000e 0x00000140   # DST_STRIDE = 320
mw.l 0x9fea1000 0x00000001   # TRANSFER_SUBMIT
md.l 0x9fea2002 1            # 等 DONE
md.l 0x86020000 8            # 读回目标
```

- [ ] **Step 2: Run on board and record results**

Expected:
- COPY: `0x8601f4c8` shows the same 32-bit words as `0x86000000`.
- FILL: `0x86020000` shows `0xf800f800` repeated (two red RGB565 pixels per word).

- [ ] **Step 3: Commit**

```bash
git add tmp/dma_uboot_cmds.txt
git commit -m "test: add 2D DMA on-board verification commands"
```

---

### Task 8: Update handoff documents

**Files:**
- Modify: `Z:\home\dorcus_t\chiplab\IP\myCPU\doc\HANDOFF_VGA_DOOM.md`
- Modify: `C:\Users\16622.DESKTOP-5S661OC\.claude\tmp\chiplab\tmp\HANDOFF_VGA_DOOM_Phase4.md`

**Interfaces:**
- Consumes: final on-board results from Task 7.
- Produces: accurate status for the next engineer.

- [ ] **Step 1: Update the Blitter section**

Replace the custom Blitter description with:

```markdown
## 2D DMA Blitter (atfox272/dma)
- Status: <PASS/FAIL> on board
- Registers: 0x1fea0000 (uncached 0x9fea0000)
- COPY: verified via 2D DMA
- FILL: implemented as 2D copy with SRC_STRIDE=0 from a pre-filled source line
- Known limitation: upstream DMA does not split 4KB-crossing bursts yet
```

- [ ] **Step 2: Commit**

```bash
git add doc/HANDOFF_VGA_DOOM.md tmp/HANDOFF_VGA_DOOM_Phase4.md
git commit -m "docs: update handoff with 2D DMA blitter status"
```

---

## Self-Review

- Spec coverage: covers vendoring, wrapper, SoC integration, interconnect hardening, build, simulation, on-board verification, docs.
- Placeholder scan: the only intentional adaptation is the testbench body in Task 6, which explicitly says to adapt `tmp/blitter_tb.v`; all other code is provided.
- Type consistency: wrapper port names match existing `blt_*` wires; register offsets match upstream testbench.
