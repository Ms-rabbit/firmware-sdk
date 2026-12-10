# 模块说明书：`sdk::motor`（通用电机抽象、通用发送调度器与 Gaia 驱动）

- **CMake Target**：`sdk::motor`（C++17 静态库，依赖 `plat::uart_bus`、`plat::sync`、`plat::base`）
- **三层清晰边界**（与 `plat::comm` 保持一致的机制/厂商/业务分离）：
  1. **通用无厂商层**（任何品牌电机直接复用）：
     - `sdk/motor/motor_types.hpp`（纯值语义物理量 `urad / urad/s / mA` 与返回码）
     - `sdk/motor/motor_driver.hpp`（设备无关抽象接口 `IMotorDriver`）
     - `sdk/motor/tx_scheduler.hpp`（**通用无厂商三优先级调度模板 `TxScheduler<kFrameLen, kFifoDepth>`**：Stop 无条件抢发 > 濒死 Target 抢发 > 10:1 防饿死 Normal FIFO，全 32 位时间戳回绕安全）
  2. **纯 Gaia 厂商门面与内部实现**（零台架硬编码、零库内全局实例）：
     - 对外入口：`sdk/motor/gaia_motor_driver.hpp`（`GaiaEnableConfig`、`GaiaInfo`、`gaia_reg`、`GaiaMotorDriver`）
     - 内部零件（`sdk/motor/detail/`）：`gaia_protocol`（无状态 20B 帧编解码 + Q7/Q15 换算）、`gaia_device`（`Info1..7` + 看门狗）、`gaia_link`（`UartBus_t` + `TxScheduler<20>` 零二次拷贝收发）、`gaia_handshake`（使能/失能协商与可选限幅自动回滚）。
  3. **业务/台架策略归还上层**：
     - `GaiaEnableConfig::current_limit_q15` / `speed_limit_q15` 为 `0` 时跳过寄存器改写与回滚直接使能；非 `0` 时自动执行“改写→回读确认→失能还原”。台架限速等业务参数由上层显式传入，驱动层零业务硬编码。

---

## 多电机装配示例

```cpp
static void startGapTimer(void* ctx) {
    static_cast<BoardGapTimer*>(ctx)->startOnce400us();
}

sdk::motor::GaiaMotorDriver motor0{g_uart_bus_0, startGapTimer, &g_gap_tim_0, /*dev_id=*/1U};
sdk::motor::GaiaMotorDriver motor1{g_uart_bus_1, startGapTimer, &g_gap_tim_1, /*dev_id=*/1U};
```


## 2. `sdk::motor::Tmc6460MotorDriver`（TMC6460 BLDC FOC 驱动）

- **头文件**：`sdk/motor/tmc6460_hw.h`、`sdk/motor/tmc6460_motor_driver.hpp`
- **CMake Target**：`sdk::motor`
- **核心特性**：
  - 封装 6 字节 SPI 寄存器帧协议，支持 `Tmc6460Config::init_regs` 可配芯片初始化寄存器表（极对数/编码器/PWM/电流环）；
  - 支持 `pos_scale_urad_per_count` / `vel_scale_urad_s_per_count` / `curr_scale_ma_per_count` 物理量标度换算；
  - `poll()` 周期轮询 `kStatusFlags (0x0060)`，命中 `fault_status_mask` 自动锁存 `Fault` 并拉低硬件使能脚。

## 3. `sdk::motor::PwmMotorDriver`（通用开环 PWM + DIR 电机驱动）

- **头文件**：`sdk/motor/pwm_motor_hw.h`、`sdk/motor/pwm_motor_driver.hpp`
- **CMake Target**：`sdk::motor`
- **核心特性**：
  - 明确为开环力矩/占空比努力值驱动：仅接受 `ControlMode::Current`，拒绝 `Position`/`Velocity`，且不伪造实测相电流；
  - 支持方向反相、换向先归零占空比保护、可选主动能耗刹车回调（`PwmMotorHwOps_t::brake`）与指令超时看门狗。
