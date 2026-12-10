# `sdk::periph` 通用板级辅助外设

- **Target**：`sdk::periph`
- **头文件**：`sdk/periph/pwm_fan_hw.h`、`sdk/periph/pwm_fan.hpp`、`sdk/periph/rgb_led_hw.h`、`sdk/periph/rgb_led.hpp`
- **能力**：
  - `PwmFan`：支持 `setDutyPermille(0)` / `stop()` 彻底停转、低温停转策略（`stop_below_temp_low`）、施密特迟滞防抖（`hysteresis_deg_c`）与 NaN 温度满速兜底；
  - `RgbLed`：零全局单例三色状态指示灯，支持 `RgbColor` 语义颜色枚举映射。
