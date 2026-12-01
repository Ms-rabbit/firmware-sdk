# 模块说明书：`sdk::strain`（多通道电桥应变片驱动）

- **CMake Target**：`sdk::strain`（C++17 静态库，零外部依赖、零第三方数学库）
- **头文件目录**：`components/include/sdk/strain/`
- **零库内全局实例**：SDK 内不保留任何全局通道数组，由板卡装配层按实际电桥通道数实例化 `StrainBridge<kChannels>` 并注入 `StrainHwOps_t + void *ctx`。

---

## 1. 模块组成与核心特性

| 文件 | 职责 |
| :--- | :--- |
| `sdk/strain/strain_hw.h` | 纯 C11 电桥底层操作表 `StrainHwOps_t + void *ctx`（ADC 读取、DAC 调零偏置、毫秒建立延时） |
| `sdk/strain/strain_bridge.hpp` | 设备无关接口 `IStrainSensor`、单份代码体的 `StrainBridgeBase` 与零堆静态模板 `StrainBridge<kChannels>` |

- **内置 1D 标量卡尔曼滤波**：数学上与一维常数模型（$F=1, H=1$）的 EKF 严格等价，彻底移除 `tinyekf` 与 `sqrtf`/`libm` 依赖。
- **12 步硬件电桥二分自平衡调零**：`calibrateChannel(ch)` 自动搜索最接近 2048 LSB 的 DAC 偏置并重置零位基准；`init(false)` 支持延迟到业务时机再手动校准。
- **双输入模式**：既支持中断/DMA 路径调用 `feedRawSample(ch, raw)`，也支持主循环直接调用 `pollRawSamples()`。
