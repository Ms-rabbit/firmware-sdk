/*!
    \file       pwm_fan.hpp
    \brief      PWM 散热风扇/水泵纯 C++17 多实例控制器（支持温控线性调速与安全占空比钳位）
*/
#pragma once

#include "sdk/periph/pwm_fan_hw.h"
#include <cstdint>

namespace sdk::periph {

struct PwmFanConfig {
    uint16_t min_duty_permille{100U};  /*!< 最低运行占空比千分比 */
    uint16_t max_duty_permille{1000U}; /*!< 最高运行占空比千分比 */
    float    temp_low_deg_c{35.0f};    /*!< 开始加速温度 (°C) */
    float    temp_high_deg_c{70.0f};   /*!< 满速温度 (°C) */
};

class PwmFan final {
public:
    explicit PwmFan(const PwmFanHwOps_t& hw_ops,
                    void*                hw_ctx = nullptr,
                    const PwmFanConfig&  cfg    = PwmFanConfig{}) noexcept
        : hw_(hw_ops),
          ctx_(hw_ctx),
          cfg_(cfg)
    {
    }

    ~PwmFan() noexcept = default;

    PwmFan(const PwmFan&)            = delete;
    PwmFan& operator=(const PwmFan&) = delete;
    PwmFan(PwmFan&&)                 = delete;
    PwmFan& operator=(PwmFan&&)      = delete;

    bool     init() noexcept;
    void     setDutyPermille(uint16_t permille) noexcept;
    uint16_t updateByTemperature(float max_temp_deg_c) noexcept;
    uint16_t currentDutyPermille() const noexcept { return duty_permille_; }

private:
    const PwmFanHwOps_t& hw_;
    void*                ctx_{nullptr};
    PwmFanConfig         cfg_{};
    uint16_t             duty_permille_{0U};
    bool                 initialized_{false};
};

} // namespace sdk::periph
