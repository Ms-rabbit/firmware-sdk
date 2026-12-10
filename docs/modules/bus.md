# 模块说明书：`plat::bus`（纯 C11 物理总线链路中间件）

- **CMake Targets**：
  - `plat::can_bus`（纯 C11 静态库，零外部依赖，Bootloader / 纯 C 工程 / App 通用）
  - `plat::uart_bus`（纯 C11 静态库，零 RTOS 依赖，裸机 / Bootloader / RTOS 通用）
  - `plat::bus`（聚合 `INTERFACE` 库，同时引入上述两者）
- **头文件目录**：`platform/include/plat/bus/`

---

## 1. 模块组成与统一抽象范式

`plat::bus` 全模块统一为 **纯 C11**，并与 `plat::storage` 保持一致的 **`*HwOps_t` 常量函数指针表 + `void *ctx`** 依赖倒置契约，零芯片寄存器头文件、零 RTOS 强依赖：

| 组件 | 头文件 | 职责 |
| :--- | :--- | :--- |
| **`CanBus_t`** | `plat/bus/can_bus_hw.h`<br>`plat/bus/can_bus.h` | 过滤远程帧、记录 RX 溢出、两阶段 TX 超时中止与防死锁硬清、Bus-Off 边沿自愈与重挂接收邮箱 |
| **`UartBus_t`** | `plat/bus/uart_bus_hw.h`<br>`plat/bus/uart_bus.h` | DMA 异步非阻塞发送状态机（`IDLE / DMA_BUSY / WIRE_SHIFTING`）、链式发送接力回调、无 OS 依赖静态环形接收字节流与物理时间戳打标 |

---

## 2. `UartBus` 与 RTOS 唤醒的正确配合方式

`plat::uart_bus` 内部已彻底移除对 FreeRTOS `StreamBuffer` 的硬依赖，改用纯 C11 单写单读环形字节流（ISR 写 `rx_head`，任务读 `rx_tail`，配对 C11 acquire/release 内存屏障）。
- 轮询/1kHz 定时任务：直接调用 `UartBus_ReadStreamTimed()`（非阻塞，耗时微秒级）；
- 若需要事件驱动唤醒阻塞任务：通过 `UartBus_RegisterRxNotifyCallback()` 注册板级回调，在回调内调用 `vTaskNotifyGiveFromISR()` 即可。


## 3. `plat::usb_hid_bus`（通用 USB CustomHID 逻辑总线）

- **头文件**：`plat/bus/usb_hid_bus_hw.h`、`plat/bus/usb_hid_bus.h`
- **CMake Target**：`plat::usb_hid_bus`（已包含于 `plat::bus`）
- **核心特性**：
  - 纯 C11、零 STM32/FreeRTOS 依赖、统一返回 `Status_t`；
  - 由调用方注入任意报文长度（如 Full-Speed 64B / High-Speed 512B）与静态环形槽位存储，同一工程可共存多种尺寸实例且零堆分配；
  - SPSC 环形队列游标（`rx_head` / `rx_tail`）、启停门控及原子计数器全部采用 Acquire/Release 内存屏障，保障 ISR 写 / 任务读并发安全。
- **典型用法**：
  1. 板级 BSP 实现 `UsbHidHwOps_t` 并在 USB OUT 中断内调用 `UsbHidBus_OnRxReport_ISR()`；
  2. 上层协议通过 `UsbHidBus_BindRxNotify()` 注册回调或 `UsbHidBus_Receive()` 轮询读取，发送调用 `UsbHidBus_Transmit()`。
