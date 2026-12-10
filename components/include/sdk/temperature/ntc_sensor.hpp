/*!
    \file       ntc_sensor.hpp
    \brief      通用 NTC 温度传感器纯 C++17 多实例驱动
    \details    1. 支持 NTC 接地（上拉固定电阻）与 NTC 接 VCC（下拉固定电阻）两种常见分压拓扑；
                2. 可选内置 1D 卡尔曼滤波与迟滞三级热保护状态机 (Normal / Warn / Derate / Cutoff)，
                   也可按需关闭仅作纯物理温度换算。
*/
#pragma once

#include "sdk/temperature/temp_hw.h"
#include <cstdint>

namespace sdk::temperature {

enum class NtcDividerTopology : uint8_t {
    NtcToGnd = 0U, /*!< 上拉固定电阻 + NTC 接地：R_ntc = R_series * adc / (adc_max - adc) */
    NtcToVcc = 1U, /*!< NTC 接 VCC + 下拉固定电阻：R_ntc = R_series * (adc_max - adc) / adc */
};

enum class ThermalLevel : uint8_t {
    Normal = 0U,
    Warn = 1U,
    Derate = 2U,
    Cutoff = 3U,
};

struct NtcSensorConfig {
    NtcDividerTopology topology{NtcDividerTopology::NtcToGnd}; /*!< 分压电路拓扑 */
    float r_series_ohm{10000.0f}; /*!< 串联固定分压电阻 (Ohm) */
    float r_nominal_ohm{10000.0f}; /*!< NTC 25°C 标称阻值 (Ohm) */
    float beta_k{3950.0f}; /*!< NTC B 值 (K) */
    uint16_t adc_max{4095U}; /*!< ADC 满量程 (12-bit = 4095) */
    bool enable_kalman{true}; /*!< 是否启用 1D 卡尔曼滤波 */
    float kalman_q{0.05f}; /*!< 1D 卡尔曼过程噪声协方差 Q */
    float kalman_r{1.0f}; /*!< 1D 卡尔曼观测噪声协方差 R */
    bool enable_thermal_guard{true}; /*!< 是否启用三级热保护状态机 */
    float warn_deg_c{65.0f}; /*!< 预警温度 (°C) */
    float derate_deg_c{75.0f}; /*!< 降额温度 (°C) */
    float cutoff_deg_c{85.0f}; /*!< 切断温度 (°C) */
    float hysteresis_deg_c{3.0f}; /*!< 热保护回差 (°C) */
};

class NtcSensor final {
   public:
    explicit NtcSensor(const TempHwOps_t &hw_ops, void *hw_ctx = nullptr,
                       const NtcSensorConfig &cfg = NtcSensorConfig{}) noexcept
        : hw_(hw_ops), ctx_(hw_ctx), cfg_(cfg) {}

    ~NtcSensor() noexcept = default;

    NtcSensor(const NtcSensor &) = delete;
    NtcSensor &operator=(const NtcSensor &) = delete;
    NtcSensor(NtcSensor &&) = delete;
    NtcSensor &operator=(NtcSensor &&) = delete;

    /*! \brief 校验硬件表与分压参数，复位滤波状态与热保护等级 */
    bool init() noexcept;
    /*! \brief 通过底层硬件回调读取一次原始 ADC 并更新温度与热保护等级 */
    bool sample() noexcept;
    /*! \brief 直接喂入原始 ADC 采样值，执行可选卡尔曼滤波、B 值换算与热保护评估 */
    float updateFromRawAdc(uint16_t raw_adc) noexcept;

    /*! \brief 在线更新 1D 卡尔曼滤波过程噪声 Q 与观测噪声 R（仅接受正有限值） */
    void setKalmanNoise(float q, float r) noexcept;

    /*! \brief 获取滤波后的原始 ADC 数值 */
    float filteredRawAdc() const noexcept { return x_; }
    /*! \brief 获取当前换算得到的摄氏温度 (°C) */
    float temperatureDegC() const noexcept { return temp_deg_c_; }
    /*! \brief 获取当前迟滞三级热保护等级 */
    ThermalLevel thermalLevel() const noexcept { return level_; }
    /*! \brief 查询最近一次采样是否处于合法 ADC 量程内 */
    bool isValid() const noexcept { return valid_; }

   private:
    float convertRawToDegC(float adc_val) const noexcept;
    void updateThermalLevel(float temp_c) noexcept;

    const TempHwOps_t &hw_;
    void *ctx_{nullptr};
    NtcSensorConfig cfg_{};

    float x_{0.0f};
    float p_{1.0f};
    float temp_deg_c_{25.0f};
    ThermalLevel level_{ThermalLevel::Normal};
    bool initialized_{false};
    bool filter_seeded_{false};
    bool valid_{false};
};

}  // namespace sdk::temperature
