# `sdk::periph` 模块契约卡片

## 定位与职责
- 提供板级通用辅助外设的无芯片依赖多实例驱动：
  - `sdk::periph::PwmFan`（[pwm_fan_hw.h](../../components/include/sdk/periph/pwm_fan_hw.h) + [pwm_fan.hpp](../../components/include/sdk/periph/pwm_fan.hpp)）：PWM 散热风扇/水泵控制器，支持线性温控调速曲线、最低/最高占空比安全钳位与异常温度（NaN）满速兜底。
  - `sdk::periph::RgbLed`（[rgb_led_hw.h](../../components/include/sdk/periph/rgb_led_hw.h) + [rgb_led.hpp](../../components/include/sdk/periph/rgb_led.hpp)）：三通道 GPIO 状态指示灯，提供统一 8 色枚举映射。
- 严格遵循零芯片寄存器头文件、零库内全局实例规范。
