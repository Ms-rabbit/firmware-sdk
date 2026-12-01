# 模块说明书：`plat::storage`（非易失块存储与环形日志引擎）

- **CMake Target**：`plat::storage`（纯 C11 静态库，Bootloader 与 App 共享）
- **头文件目录**：`platform/include/plat/storage/`
- **依赖关系**：仅单向依赖 `plat::base`（`byte_order.h` / `crc32.h`），**零芯片寄存器/零 BSP/零 RTOS 依赖**

---

## 1. 两大引擎选型对比

| 引擎 | 头文件 | 适用场景 | 磨损均衡与抗掉电策略 |
| :--- | :--- | :--- | :--- |
| **`StorageBlock`** | `plat/storage/storage_block.h` | 低频关键配置（如板号 `BoardConfig`、OTA 启动记录 `BootRecord`，载荷 `1~64 B`） | A/B 双扇区 Ping-Pong 轮转；等值免擦除；两阶段提交（先写数据+CRC，最后写 64-bit Commit Token），写入中途掉电自动回滚旧副本 |
| **`StorageJournal`** | `plat/storage/storage_journal.h` | 高频单调递增计数器（如上电计数 `boot_counter`） | 单扇区内按 32B 槽位顺序追加，满扇区后自动擦除轮转至 Slot 0，最大化擦写寿命 |

---

## 2. 硬件依赖倒置接入方式（`StorageHwOps_t`）

SDK 不包含任何芯片头文件。板卡项目只需在 `bsp/bsp_flash.c` 中实现读/双字写/擦除函数，并导出一个常驻 Flash `.rodata` 的操作表：

```c
#include "plat/storage/storage_block.h"

/* 在板卡 bsp_flash.c 中定义： */
const StorageHwOps_t g_bsp_flash_ops = {
    .begin_read  = bspFlashBeginRead,   /* 可选，无需控制 Cache 时填 NULL */
    .end_read    = bspFlashEndRead,
    .begin_write = bspFlashBeginWrite,
    .end_write   = bspFlashEndWrite,
    .read        = bspFlashRead,        /* 必填 */
    .program8    = bspFlashProgram8,    /* 必填，64-bit 双字编程 */
    .erase_block = bspFlashEraseBlock   /* 必填，按扇区地址擦除 */
};

/* 业务配置：同一芯片多块存储介质只需传入各自的 hw_ops 与 hw_ctx */
static const StorageBlock_Config_t kBoardCfg = {
    .hw_ops       = &g_bsp_flash_ops,
    .hw_ctx       = NULL,
    .base_addr    = 0x0807D000U,
    .block_size   = 4096U,
    .magic        = STORAGE_BLOCK_MAGIC_DEFAULT,
    .commit_token = STORAGE_BLOCK_COMMIT_DEFAULT,
    .payload_size = 4U
};
```

---

## 3. 磁盘二进制布局（与产线 SWD 校验脚本 100% 兼容）

### `StorageBlock` 记录帧（`N = payload_size`，默认 4 字节总长 32B）
- `[0..3]`：`magic` (LE32)
- `[4..5]`：`version = 1` (LE16)
- `[6..7]`：`record_len` (LE16)
- `[8..11]`：`generation` (LE32，`> 0`)
- `[12 .. 12+N-1]`：`payload`
- `[12+N .. 15+N]`：`crc32` (LE32，覆盖 `[0 .. 12+N-1]`)
- `[16+N .. commit_offset-1]`：`reserved` + 8 字节对齐填充（必须全 0）
- `[commit_offset .. commit_offset+7]`：`commit_token` (LE64，第二阶段最后写入)

### `StorageJournal` 记录帧（固定 32B）
- `[0..3]`：`magic` (LE32)
- `[4..7]`：`count` (LE32)
- `[8..11]`：`count` 双备份副本 (LE32)
- `[12..15]`：`0`
- `[16..19]`：`crc32` (LE32，覆盖 `[0..15]`)
- `[20..23]`：`0`
- `[24..31]`：`commit_marker` (LE64，最后写入)
