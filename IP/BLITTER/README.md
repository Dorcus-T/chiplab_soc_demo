# 2D Blitter 使用说明（软件适配参考）

## 1. 概述

Blitter 是一个 AXI 从设备（CPU 配置寄存器）+ AXI 主设备（读写 DDR3 显存）的 2D 加速器。

- 支持 **FILL**：用单一 RGB565 颜色填充矩形。
- 支持 **COPY**：把源矩形复制到目标矩形。
- 显存格式：RGB565，每 32 位字包含 **2 个像素**（高 16 位 = 像素 x+1，低 16 位 = 像素 x）。
- 当前 VGA：640×480@60，framebuffer stride = **1280 字节** = 320 words。

## 2. 地址与寄存器

物理基地址：`0x1fea0000`

软件访问别名：

| 访问方式 | 地址 |
|---|---|
| 物理地址 | `0x1fea0000` |
| U-Boot/裸机 uncached | `0x9fea0000` |
| Linux uncached ioremap | `ioremap(0x1fea0000, ...)` |
| Linux cached（不建议直接配寄存器） | `0xbfea0000` |

寄存器偏移（均为 32 位，必须 4 字节对齐访问）：

| 偏移 | 名称 | 读写 | 说明 |
|---|---|---|---|
| `0x00` | SRC_ADDR | RW | COPY 源地址，物理地址，4 字节对齐 |
| `0x04` | DST_ADDR | RW | FILL/COPY 目标地址，物理地址，4 字节对齐 |
| `0x08` | SRC_STRIDE | RW | 源行距（字节），COPY 使用 |
| `0x0C` | DST_STRIDE | RW | 目标行距（字节），FILL/COPY 使用 |
| `0x10` | WIDTH | RW | 矩形宽度（像素），**必须为偶数** |
| `0x14` | HEIGHT | RW | 矩形高度（像素） |
| `0x18` | COLOR | RW | FILL 颜色（RGB565，低 16 位有效） |
| `0x1C` | CTRL | RW | bit0 START（写 1 启动），bit1 OP（0=FILL，1=COPY），bit2 IRQ_EN |
| `0x20` | STATUS | RC/写清 | bit0 BUSY（只读），bit1 DONE（写 1 清，新逻辑启动时自动清），bit2 ERR（写 1 清） |

> **寄存器访问说明**
>
> - **START 位于配置 cache line 的最高地址 `0x1C`**，从端已支持 cache line burst 写。因此可以 cached 映射配置寄存器，只要配置完后主动 `cacop 0x2` 写回该 cache line，硬件会按地址顺序先收参数、最后收 START。
> - STATUS 在 `0x20`，属于另一条 cache line；读取 STATUS 建议用 uncached/volatile，避免缓存到旧状态。
> - U-Boot/裸机仍可用 `0x9fea0000` uncached 单拍写，兼容。
> - 如果使用 cached 写，**必须保证 CTRL（0x1C）是最后一次写回**；软件流程见下文“cached 写流程”。

## 3. 启动语义（新逻辑，减少 uncached 写）

- 启动条件：**写 CTRL 且 bit0=1**，即 `start_wr` 脉冲。
- 不再依赖 CTRL[0] 上升沿，因此 **CTRL 已经等于 3 时再写一次 3 也能再次启动**。
- 启动时硬件**自动清 DONE/ERR**，软件不需要先写 STATUS 清状态。
- 操作类型（FILL/COPY）在启动写入时取 `s_wdata[1]`，所以可以直接从 FILL 切到 COPY。
- 操作完成后不会自动重启，必须再写一次 CTRL 才会启动下一次。

## 3.1 AXI 从方写 FIFO

- 从方内置 **8 深度 write-beat FIFO**，用于缓冲 CPU 发来的寄存器写数据。
- `WREADY` 只在 FIFO 满时拉低，不满时持续握手。
- **写完成 = 写入 FIFO**：B 在最后一拍 W 被 FIFO 接受时即返回，不需要等寄存器真正落位；寄存器在后台逐拍从 FIFO 出队写入。
- 因此即使当前 `axi_bridge` 同一时间只允许 1 个 outstanding 写事务，B 提前返回也能让 CPU 更快发起下一次写；若后续 bridge 支持多 outstanding，收益更大。
- 单次 cache line burst（8 beats）可被完整接收并顺序落寄存器。

## 4. 标准编程流程

> 下面的 `while` 等待循环是裸机/简单测试用法。**驱动中提交路径不应阻塞等待**，应写完 CTRL 立即返回，通过中断或 `fb_sync`/poll 异步等待完成。

### 4.1 FILL（uncached 单拍写）

```c
// 假设 base = ioremap(0x1fea0000, 0x24)
writel(dst_addr,   base + 0x04);   // DST_ADDR
writel(dst_stride, base + 0x0C);   // DST_STRIDE
writel(width,      base + 0x10);   // WIDTH（偶数）
writel(height,     base + 0x14);   // HEIGHT
writel(color,      base + 0x18);   // COLOR
writel(0x1,        base + 0x1C);   // CTRL = FILL + START（自动清 DONE/ERR）

// 等待完成
while (!(readl(base + 0x20) & 0x2)) {
    if (readl(base + 0x20) & 0x4) { /* 错误处理 */ }
}
```

### 4.2 COPY（uncached 单拍写）

```c
writel(src_addr,   base + 0x00);   // SRC_ADDR
writel(dst_addr,   base + 0x04);   // DST_ADDR
writel(src_stride, base + 0x08);   // SRC_STRIDE
writel(dst_stride, base + 0x0C);   // DST_STRIDE
writel(width,      base + 0x10);   // WIDTH（偶数）
writel(height,     base + 0x14);   // HEIGHT
writel(0x3,        base + 0x1C);   // CTRL = COPY + START（自动清 DONE/ERR）

while (!(readl(base + 0x20) & 0x2)) {
    if (readl(base + 0x20) & 0x4) { /* 错误处理 */ }
}
```

### 4.3 重复执行同一操作

每次只需重新写需要的参数，再写一次 CTRL 即可：

```c
writel(0x3, base + 0x1C);   // 再次 COPY
// 不需要先写 0x2，也不需要清 STATUS
```

### 4.4 cached 写流程（推荐给 Linux 驱动）

配置寄存器在 `0x00~0x1C` 正好是一条 32B cache line，CTRL 在最高地址 `0x1C`。用 cached 映射时：

```c
// 假设 cfg = ioremap_cache(0x1fea0000, 0x20); status = ioremap(0x1fea0020, 0x4);
u32 *cfg = ...;

cfg[0] = src_addr;    // 0x00
cfg[1] = dst_addr;    // 0x04
cfg[2] = src_stride;  // 0x08
cfg[3] = dst_stride;  // 0x0C
cfg[4] = width;       // 0x10
cfg[5] = height;      // 0x14
cfg[6] = color;       // 0x18
cfg[7] = 0x3;         // 0x1C CTRL = COPY + START（最后写）

// 主动写回这条 cache line，硬件按地址顺序收参数，最后收 START
cacop 0x2, 0, cfg;   // 伪代码：对 cfg 所在行执行写回

// 等待完成（STATUS 必须 uncached 读）
while (!(readl(status) & 0x2)) { ... }
```

注意：
- `cacop 0x2` 具体编码以 LoongArch 工具链/内核封装为准；
- 如果只改了部分参数，也必须把整条 line 写回；
- STATUS 在 `0x20`，不要用 cached 读。

## 5. 地址计算

- 像素坐标 `(x, y)`，显存基地址 `fb`，stride `S`（字节）：
  - 地址 = `fb + y*S + x*2`
- 因为每个 32 位字 2 个像素，`WIDTH` 必须为偶数；若奇数，可向上取偶并配合软件掩码，或暂时不支持。
- 源/目标地址必须 **4 字节对齐**。
- 硬件按 32 位字突发（burst = 16 words = 32 像素）。

## 6. 中断

- `CTRL[2] = 1` 时，操作完成且 DONE 置位会产生 `irq`。
- **接线**：`blt_irq` → SoC `int_out[5]` → CPU `intrpt[5]` → ESTAT[7]（需在 DTS/驱动中为该中断线分配对应中断号）。
- 中断服务程序读 STATUS，确认 DONE 后：
  - 新逻辑下不需要写 STATUS 清 DONE（下次启动会自动清）；
  - 若需要清除以便调试，仍可写 `0x2` 到 STATUS。
- 驱动建议用 `request_irq` + `complete()`/`wake_up()` 实现异步完成，不要在提交路径忙等。

## 7. Linux/驱动适配注意事项

### 7.1 Cache 一致性

Blitter 直接读写 DDR3，CPU 侧 framebuffer 可能被 DCache 缓存：

- **Blitter 配置寄存器**可以 cached 映射（`ioremap_cache` 0x1fea0000 长度 0x20），但配置后必须 `cacop 0x2` 写回整条 cache line；CTRL 在 `0x1C` 最高地址，保证写回顺序为“先参数后 START”。
- **STATUS** 在 `0x20`，应 uncached 读（`ioremap` 0x1fea0020），避免缓存旧状态。
- 如果不想处理 cached 写回，也可全部用 uncached 单拍写，效果相同。
- **FILL/COPY 前**：如果源区域由 CPU 写入，需 `dma_map_single`/`dma_sync_single_for_device` 或 `flush_dcache_range`。
- **FILL/COPY 后**：CPU 读目标区域前需 `invalidate_dcache_range`。
- 如果 framebuffer 使用 uncached/ioremap_wc，则无需 flush。

### 7.2 fbdev 加速钩子

可在驱动中实现：

- `fb_fillrect()` → 只提交 Blitter FILL，不等待；
- `fb_copyarea()` → 只提交 Blitter COPY，不等待；
- `fb_sync()` → 等待 BUSY/DONE（供需要同步的场景）。

### 7.3 建议的 ioctl/字符设备

如果不想直接挂钩 fbdev，可提供 `/dev/blitter`：

```c
struct blitter_op {
    uint32_t op;        // 0=FILL, 1=COPY
    uint32_t src_addr;  // COPY 用
    uint32_t dst_addr;
    uint32_t src_stride;
    uint32_t dst_stride;
    uint32_t width;     // 像素，偶数
    uint32_t height;
    uint32_t color;     // FILL 用 RGB565
};
```

驱动 ioctl 内部执行“写配置 + 写 CTRL 启动 + 等待 DONE”。

## 8. 错误与调试

- `STATUS[0]` BUSY：正在运行，不能启动新操作。
- `STATUS[1]` DONE：上次操作完成。
- `STATUS[2]` ERR：错误（当前 RTL 未产生 ERR，保留位）。
- 若长时间 BUSY，检查：
  - 地址是否 4 字节对齐；
  - WIDTH 是否为偶数；
  - SRC/DST 是否越界到无效 DDR；
  - stride 是否合理。

## 9. U-Boot 快速命令

```text
# FILL 200x100 红色 @ (100,100)
mw.l 0x9fea0004 0x0601f4c8   # DST_ADDR
mw.l 0x9fea000c 0x00000500   # DST_STRIDE
mw.l 0x9fea0010 0x000000c8   # WIDTH
mw.l 0x9fea0014 0x00000064   # HEIGHT
mw.l 0x9fea0018 0x0000f800   # COLOR
mw.l 0x9fea001c 0x00000001   # CTRL = FILL + START
md.l 0x9fea0020 1            # STATUS

# COPY 200x100 @ (300,200)
mw.l 0x9fea0000 0x06000000   # SRC_ADDR
mw.l 0x9fea0004 0x0603ea58   # DST_ADDR
mw.l 0x9fea0008 0x00000500   # SRC_STRIDE
mw.l 0x9fea000c 0x00000500   # DST_STRIDE
mw.l 0x9fea0010 0x000000c8   # WIDTH
mw.l 0x9fea0014 0x00000064   # HEIGHT
mw.l 0x9fea001c 0x00000003   # CTRL = COPY + START
md.l 0x9fea0020 1            # STATUS
```

## 10. 当前状态

- 硬件 RTL：`IP/BLITTER/blitter.v`
- 仿真：`tmp/blitter_wlast_tb.v`（FILL 200×100、COPY、重复 COPY、无自动重启、burst 配置 FILL）
- 已支持：
  - FILL/COPY；
  - 写 CTRL 即启动，启动自动清 STATUS；
  - 从端支持 cache line burst 写（寄存器 0x00~0x1C 一条 32B line，CTRL 在 0x1C 最高地址）；
  - cached 写回 + `cacop 0x2` 的安全启动顺序；
  - AXI 从方 8 深度 write-beat FIFO，B 入队即返回；
  - 宽行 COPY（≥256 words）通过 32 位 remain_words 计算，不再 8 位回绕。
- 已修复：
  - FILL WLAST 晚一拍导致 interconnect 卡死；
  - DONE 单周期脉冲丢失；
  - 启动从上升沿改为“写 CTRL 即启动”；
  - 启动自动清 STATUS；
  - `remain_words` 用 8 位导致剩余 256 words 时算出 burst_len=255，COPY 因读 FIFO 只有 32 深而卡死；改为 32 位计算。
