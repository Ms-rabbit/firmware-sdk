/*!
    \file       pwm_fan.cpp
    \brief      PWM 散热风扇/水泵多实例控制器实现（支持 0 占空比停转与迟滞温控）
*/
#include "sdk/periph/pwm_fan.hpp"
#include <cmath>

namespace sdk::periph {

/*! \brief 校验硬件表与配置参数，设置初始停转或最低起转占空比 */
bool PwmFan::init() noexcept {
    if (!PwmFanHw_IsValid(&hw_) || cfg_.min_duty_permille > cfg_.max_duty_permille ||
        cfg_.max_duty_permille > 1000U || !std::isfinite(cfg_.hysteresis_deg_c) ||
        cfg_.hysteresis_deg_c < 0.0f) {
        initialized_ = false;
        return false;
    }
    if (hw_.init != nullptr && !hw_.init(ctx_)) {
        initialized_ = false;
        return false;
    }

    initialized_ = true;
    thermal_active_ = !cfg_.stop_below_temp_low;
    if (cfg_.stop_below_temp_low) {
        stop();
    } else {
        setDutyPermille(cfg_.min_duty_permille);
    }
    return true;
}

/*! \brief 立即将占空比清零停转并复位温控迟滞状态 */
void PwmFan::stop() noexcept {
    if (!initialized_) {
        return;
    }
    duty_permille_ = 0U;
    thermal_active_ = false;
    hw_.set_duty_permille(ctx_, 0U);
}

/*! \brief 下发占空比千分比（0 停转，非零按 [min_duty, max_duty] 钳位） */
void PwmFan::setDutyPermille(uint16_t permille) noexcept {
    if (!initialized_) {
        return;
    }
    if (permille == 0U) {
        stop();
        return;
    }
    if (permille < cfg_.min_duty_permille) {
        permille = cfg_.min_duty_permille;
    } else if (permille > cfg_.max_duty_permille) {
        permille = cfg_.max_duty_permille;
    }
    duty_permille_ = permille;
    hw_.set_duty_permille(ctx_, duty_permille_);
}

/*! \brief 按最高温度与迟滞回差线性调节风扇占空比（NaN 兜底满速） */
uint16_t PwmFan::updateByTemperature(float max_temp_deg_c) noexcept {
    if (!initialized_) {
        return 0U;
    }
    if (!std::isfinite(max_temp_deg_c)) {
        /* 温度异常时默认满速散热兜底 */
        thermal_active_ = true;
        setDutyPermille(cfg_.max_duty_permille);
        return duty_permille_;
    }

    const float hyst = cfg_.hysteresis_deg_c;
    if (!thermal_active_) {
        if (max_temp_deg_c < cfg_.temp_low_deg_c) {
            if (cfg_.stop_below_temp_low) {
                stop();
            } else {
                setDutyPermille(cfg_.min_duty_permille);
            }
            return duty_permille_;
        }
        thermal_active_ = true;
    } else if (max_temp_deg_c <= (cfg_.temp_low_deg_c - hyst)) {
        thermal_active_ = false;
        if (cfg_.stop_below_temp_low) {
            stop();
        } else {
            setDutyPermille(cfg_.min_duty_permille);
        }
        return duty_permille_;
    }

    if (max_temp_deg_c >= cfg_.temp_high_deg_c || cfg_.temp_high_deg_c <= cfg_.temp_low_deg_c) {
        setDutyPermille(cfg_.max_duty_permille);
    } else if (max_temp_deg_c <= cfg_.temp_low_deg_c) {
        setDutyPermille(cfg_.min_duty_permille);
    } else {
        const float ratio =
            (max_temp_deg_c - cfg_.temp_low_deg_c) / (cfg_.temp_high_deg_c - cfg_.temp_low_deg_c);
        const float span = static_cast<float>(cfg_.max_duty_permille - cfg_.min_duty_permille);
        const uint16_t target =
            static_cast<uint16_t>(static_cast<float>(cfg_.min_duty_permille) + ratio * span + 0.5f);
        setDutyPermille(target);
    }
    return duty_permille_;
}

}  // namespace sdk::periph
