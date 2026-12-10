/*!
    \file       pwm_fan.hpp
    \brief      PWM 散热风扇/水泵纯 C++17 多实例控制器（支持 0 占空比停转、迟滞温控与安全钳位）
*/
#pragma once

#include "sdk/periph/pwm_fan_hw.h"
#include <cstdint>

namespace sdk::periph {

struct PwmFanConfig {
    uint16_t min_duty_permille{100U}; /*!< 非零运行时的最低起转占空比千分比 (1..max) */
    uint16_t max_duty_permille{1000U}; /*!< 最高运行占空比千分比 (<= 1000) */
    float temp_low_deg_c{35.0f}; /*!< 温控启动/加速下限温度 (°C) */
    float temp_high_deg_c{70.0f}; /*!< 温控满速温度 (°C) */
    float hysteresis_deg_c{2.0f}; /*!< 温控迟滞回差 (°C)，防止阈值附近频繁启停或抖动 */
    bool stop_below_temp_low{
        false}; /*!< true: 低于 temp_low - hysteresis 彻底停转 (0)；false: 保持 min_duty */
};

class PwmFan final {
   public:
    explicit PwmFan(const PwmFanHwOps_t &hw_ops, void *hw_ctx = nullptr,
                    const PwmFanConfig &cfg = PwmFanConfig{}) noexcept
        : hw_(hw_ops), ctx_(hw_ctx), cfg_(cfg) {}

    ~PwmFan() noexcept = default;

    PwmFan(const PwmFan &) = delete;
    PwmFan &operator=(const PwmFan &) = delete;
    PwmFan(PwmFan &&) = delete;
    PwmFan &operator=(PwmFan &&) = delete;

    /*! \brief 校验硬件表与占空比范围，按 stop_below_temp_low 决定初始停转或最低速 */
    bool init() noexcept;
    /*! \brief 设置风扇占空比千分比（0 彻底停转，非零按 [min_duty, max_duty] 钳位） */
    void setDutyPermille(uint16_t permille) noexcept;
    /*! \brief 立即将风扇占空比清零彻底停转并复位温控迟滞状态 */
    void stop() noexcept;
    /*! \brief stop() 的语义别名，彻底关停风扇 */
    void disable() noexcept { stop(); }
    /*! \brief 按当前最高温度执行带迟滞回差的线性调速（NaN 兜底满速散热） */
    uint16_t updateByTemperature(float max_temp_deg_c) noexcept;
    /*! \brief 查询当前生效的风扇占空比千分比 (0..1000) */
    uint16_t currentDutyPermille() const noexcept { return duty_permille_; }

   private:
    const PwmFanHwOps_t &hw_;
    void *ctx_{nullptr};
    PwmFanConfig cfg_{};
    uint16_t duty_permille_{0U};
    bool thermal_active_{false};
    bool initialized_{false};
};

}  // namespace sdk::periph
