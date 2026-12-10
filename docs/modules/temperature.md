# `sdk::temperature` 温度传感与热保护

- **Target**：`sdk::temperature`
- **头文件**：`sdk/temperature/temp_hw.h`、`sdk/temperature/ntc_sensor.hpp`
- **能力**：
  - `NtcSensor`：支持 `NtcDividerTopology::NtcToGnd`（上拉固定电阻）与 `NtcToVcc`（下拉固定电阻）双分压拓扑；
  - 1D 标量卡尔曼滤波（`enable_kalman`）与迟滞三级热保护状态机（`enable_thermal_guard`：`Normal`/`Warn`/`Derate`/`Cutoff`）均可独立开关配置。
