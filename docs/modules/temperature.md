# `sdk::temperature` 模块契约卡片

## 定位与职责
- 提供与芯片无关的 **NTC/ADC 温度传感器** 多实例驱动 `sdk::temperature::NtcSensor`。
- 内置 **1D 标量卡尔曼滤波**（支持在线调参 `Q`/`R`）、B 值热敏电阻温度换算与 **三级迟滞热保护状态机**（`Normal` / `Warn` / `Derate` / `Cutoff`）。
- 底层硬件通过纯 C11 操作表 [temp_hw.h](../../components/include/sdk/temperature/temp_hw.h) (`TempHwOps_t + void *ctx`) 注入，零芯片头文件、零全局单例。

## 典型接入方式
1. 板卡 BSP 实现 `TempHwOps_t::read_raw_adc`；
2. 应用层构造 `sdk::temperature::NtcSensor(hw_ops, &ctx, cfg)`，在周期任务中调用 `sample()` 或 `updateFromRawAdc()`；
3. 读取 `temperatureDegC()` 与 `thermalLevel()` 执行降额或切断保护。
