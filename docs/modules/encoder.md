# 模块说明书：`sdk::encoder`（位置编码器抽象与 MPS MA600 驱动）

- **CMake Target**：`sdk::encoder`（C++17 静态库，依赖 `plat::base`）
- **头文件目录**：`components/include/sdk/encoder/`
- **零库内全局实例**：所有 `Ma600` 实例均由板卡主程序按实际 SPI/CSN 数量声明，构造时注入一次 `Ma600HwOps_t + void *ctx`。

---

## 1. 模块组成

| 文件 | 职责 |
| :--- | :--- |
| `sdk/encoder/encoder.hpp` | 设备无关位置编码器抽象接口 `IEncoder` 与物理量读数 `EncoderReading`（`position_urad`） |
| `sdk/encoder/ma600_hw.h` | 纯 C11 SPI 硬件操作表 `Ma600HwOps_t + void *ctx`（阻塞 16-bit 必选，DMA 流水线可选） |
| `sdk/encoder/ma600.hpp` | `Ma600` 精简驱动类 + `ma600_reg` 寄存器地址常量；SPI 帧原语全部内聚在内部并受 `BusGuard` 保护 |

---

## 2. 核心设计要点

- **禁止绕过总线锁**：不再对外暴露独立 `ma600_protocol` 自由函数层，所有寄存器读写统一经 `Ma600::readReg()` / `writeReg()` 并自动由 `BusGuard` 防止与 DMA 采样冲突。
- **多颗 MA600 共存**：只需一份驻留 Flash `.rodata` 的 `const Ma600HwOps_t`，为每颗编码器传入不同的 `ctx`（例如 SPI + CSN 句柄）即可独立实例化。
- **仅阻塞轮询板卡**：可将 `start_dma_transfer` / `is_dma_busy` 置 `NULL`，使用 `readAngle()` 周期读取。


## 2. `sdk::encoder::Kth7823`（16-bit SPI 磁编码器驱动）

- **头文件**：`sdk/encoder/kth7823_hw.h`、`sdk/encoder/kth7823.hpp`
- **CMake Target**：`sdk::encoder`
- **核心特性**：
  - 实现 `IEncoder` 契约，支持单 MCU 多实例挂载；
  - 内置上电与运行态断线消抖（`0xFFFF` / 持续 `0x0000`）、无应答计数、单步物理跳变滤除与机械零偏归一化；
  - 仅在完成首次有效采样且无故障时 `isOnline()` 才返回 `true`，彻底避免上电即断线误报在线。
