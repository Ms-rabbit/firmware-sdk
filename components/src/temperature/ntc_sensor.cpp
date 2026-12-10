/*!
    \file       ntc_sensor.cpp
    \brief      通用 NTC 温度传感器驱动实现（双分压拓扑、可选 1D 卡尔曼与三级热保护）
*/
#include "sdk/temperature/ntc_sensor.hpp"
#include <cmath>

namespace sdk::temperature {

namespace {
constexpr float kKelvinOffset = 273.15f;
constexpr float kNominalTempK = 298.15f; /* 25.0 °C */
}  // namespace

/*! \brief 校验硬件表与分压参数并初始化滤波及热保护状态 */
bool NtcSensor::init() noexcept {
    if (!TempHw_IsValid(&hw_) || cfg_.adc_max == 0U || cfg_.beta_k <= 0.0f ||
        cfg_.r_series_ohm <= 0.0f || cfg_.r_nominal_ohm <= 0.0f) {
        initialized_ = false;
        return false;
    }

    if (hw_.init != nullptr && !hw_.init(ctx_)) {
        initialized_ = false;
        return false;
    }

    x_ = 0.0f;
    p_ = 1.0f;
    temp_deg_c_ = 25.0f;
    level_ = ThermalLevel::Normal;
    filter_seeded_ = false;
    valid_ = false;
    initialized_ = true;
    return true;
}

/*! \brief 在线更新 1D 卡尔曼滤波噪声参数 Q/R */
void NtcSensor::setKalmanNoise(float q, float r) noexcept {
    if (q > 0.0f && std::isfinite(q)) {
        cfg_.kalman_q = q;
    }
    if (r > 0.0f && std::isfinite(r)) {
        cfg_.kalman_r = r;
    }
}

/*! \brief 读取一次底层 ADC 原始值并更新温度与热保护等级 */
bool NtcSensor::sample() noexcept {
    if (!initialized_) {
        return false;
    }

    uint16_t raw_adc = 0U;
    if (!hw_.read_raw_adc(ctx_, &raw_adc)) {
        valid_ = false;
        return false;
    }

    (void)updateFromRawAdc(raw_adc);
    return valid_;
}

/*! \brief 根据原始 ADC 数值执行可选卡尔曼滤波、B 值换算与热保护评估 */
float NtcSensor::updateFromRawAdc(uint16_t raw_adc) noexcept {
    if (raw_adc == 0U || raw_adc >= cfg_.adc_max) {
        valid_ = false;
        return x_;
    }

    const float z = static_cast<float>(raw_adc);
    if (!cfg_.enable_kalman || !filter_seeded_) {
        x_ = z;
        p_ = 1.0f;
        filter_seeded_ = true;
    } else {
        /* 1D 标量卡尔曼 Predict + Update */
        const float p_pred = p_ + cfg_.kalman_q;
        const float denom = p_pred + cfg_.kalman_r;
        const float k = (denom > 0.0f) ? (p_pred / denom) : 0.0f;
        x_ = x_ + k * (z - x_);
        p_ = (1.0f - k) * p_pred;
    }

    temp_deg_c_ = convertRawToDegC(x_);
    if (cfg_.enable_thermal_guard) {
        updateThermalLevel(temp_deg_c_);
    } else {
        level_ = ThermalLevel::Normal;
    }
    valid_ = true;
    return x_;
}

/*! \brief 按分压拓扑（NtcToGnd / NtcToVcc）与 Steinhart-Hart B 值公式换算摄氏温度 */
float NtcSensor::convertRawToDegC(float adc_val) const noexcept {
    const float max_f = static_cast<float>(cfg_.adc_max);
    if (adc_val <= 1.0f || adc_val >= (max_f - 1.0f)) {
        return temp_deg_c_;
    }

    const float r_ntc = (cfg_.topology == NtcDividerTopology::NtcToVcc)
                            ? (cfg_.r_series_ohm * (max_f - adc_val) / adc_val)
                            : (cfg_.r_series_ohm * adc_val / (max_f - adc_val));
    if (r_ntc <= 0.0f) {
        return temp_deg_c_;
    }

    const float inv_t =
        (1.0f / kNominalTempK) + (std::log(r_ntc / cfg_.r_nominal_ohm) / cfg_.beta_k);
    if (inv_t <= 0.0f) {
        return temp_deg_c_;
    }
    return (1.0f / inv_t) - kKelvinOffset;
}

/*! \brief 基于回差迟滞更新 Normal / Warn / Derate / Cutoff 三级热保护等级 */
void NtcSensor::updateThermalLevel(float temp_c) noexcept {
    const float h = (cfg_.hysteresis_deg_c > 0.0f) ? cfg_.hysteresis_deg_c : 0.0f;

    switch (level_) {
        case ThermalLevel::Normal:
            if (temp_c >= cfg_.cutoff_deg_c) {
                level_ = ThermalLevel::Cutoff;
            } else if (temp_c >= cfg_.derate_deg_c) {
                level_ = ThermalLevel::Derate;
            } else if (temp_c >= cfg_.warn_deg_c) {
                level_ = ThermalLevel::Warn;
            }
            break;

        case ThermalLevel::Warn:
            if (temp_c >= cfg_.cutoff_deg_c) {
                level_ = ThermalLevel::Cutoff;
            } else if (temp_c >= cfg_.derate_deg_c) {
                level_ = ThermalLevel::Derate;
            } else if (temp_c < (cfg_.warn_deg_c - h)) {
                level_ = ThermalLevel::Normal;
            }
            break;

        case ThermalLevel::Derate:
            if (temp_c >= cfg_.cutoff_deg_c) {
                level_ = ThermalLevel::Cutoff;
            } else if (temp_c < (cfg_.derate_deg_c - h)) {
                level_ = (temp_c >= cfg_.warn_deg_c) ? ThermalLevel::Warn : ThermalLevel::Normal;
            }
            break;

        case ThermalLevel::Cutoff:
            if (temp_c < (cfg_.cutoff_deg_c - h)) {
                if (temp_c >= cfg_.derate_deg_c) {
                    level_ = ThermalLevel::Derate;
                } else if (temp_c >= cfg_.warn_deg_c) {
                    level_ = ThermalLevel::Warn;
                } else {
                    level_ = ThermalLevel::Normal;
                }
            }
            break;
    }
}

}  // namespace sdk::temperature
