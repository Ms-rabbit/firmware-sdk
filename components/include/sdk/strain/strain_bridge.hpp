/*!
    \file       strain_bridge.hpp
    \brief      多通道电桥应变片纯 C++17 驱动类 (零全局实例、零第三方 EKF 依赖)
    \details    1. 零库内全局实例：由板卡装配层按通道数实例化 StrainBridge<kChannels> 并注入 StrainHwOps_t + ctx；
                2. 内置一维标量卡尔曼滤波（与 1x1 F=1, H=1 EKF 数学严格等价，零 sqrtf / 零矩阵库依赖）；
                3. 支持 12 步硬件电桥二分自平衡调零、软件去皮、欠幅/溢出/未校准/硬件故障诊断；
                4. 非模板基类 StrainBridgeBase 承载全部实现，避免多通道数实例化代码膨胀。
*/
#pragma once

#include "sdk/strain/strain_hw.h"
#include <cstdint>

namespace sdk::strain {

enum class StrainError : uint8_t {
    None         = 0U,
    Overflow     = 1U, /*!< ADC 溢出 (>= 4085 LSB) */
    Underflow    = 2U, /*!< ADC 欠幅 (<= 10 LSB) */
    Uncalibrated = 3U, /*!< 尚未完成电桥平衡校准 */
    Hardware     = 4U  /*!< 底层 ADC/DAC 硬件访问故障 */
};

struct StrainFilterConfig {
    float q{0.001f}; /*!< 过程噪声方差 */
    float r{1.37f};  /*!< 测量噪声方差 */
};

struct StrainReading {
    uint16_t    raw_lsb{2048U};
    uint16_t    filtered_lsb{2048U};
    uint16_t    dac_bias_lsb{2048U};
    uint16_t    tare_offset_lsb{2048U};
    int16_t     net_lsb{0};
    bool        calibrated{false};
    StrainError error{StrainError::Uncalibrated};
};

struct StrainChannelState {
    uint8_t            id{0U};
    volatile uint16_t  raw_value{2048U};
    uint16_t           filter_value{2048U};
    uint16_t           dac_value{2048U};
    uint16_t           offset{2048U};
    int16_t            net_value{0};
    bool               is_calibrated{false};
    StrainError        error{StrainError::Uncalibrated};
    StrainFilterConfig filter_cfg{};
    float              kf_x{2048.0f};
    float              kf_p{1.0f};
};

/*! \brief 设备无关的应变片传感器阵列抽象接口 */
class IStrainSensor {
public:
    virtual ~IStrainSensor() = default;

    virtual bool    init(bool auto_calibrate = true) noexcept = 0;
    virtual uint8_t channelCount() const noexcept             = 0;
    virtual void    update() noexcept                         = 0;
    virtual bool    readChannel(uint8_t ch, StrainReading& out) const noexcept = 0;
    virtual bool    isAllCalibrated() const noexcept          = 0;
};

/*! \brief 非模板核心实现基类（单份代码体，由派生模板类提供静态零堆存储） */
class StrainBridgeBase : public IStrainSensor {
public:
    static constexpr uint16_t kAdcMidLsb            = 2048U;
    static constexpr uint16_t kAdcMaxLsb            = 4095U;
    static constexpr uint16_t kUnderflowThreshold   = 10U;
    static constexpr uint16_t kOverflowThreshold    = 4085U;
    static constexpr uint8_t  kCalibrationSteps     = 12U;
    static constexpr uint32_t kDefaultSettleDelayMs = 10U;

    StrainBridgeBase(const StrainBridgeBase&)            = delete;
    StrainBridgeBase& operator=(const StrainBridgeBase&) = delete;
    StrainBridgeBase(StrainBridgeBase&&)                 = delete;
    StrainBridgeBase& operator=(StrainBridgeBase&&)      = delete;

    bool    init(bool auto_calibrate = true) noexcept override;
    uint8_t channelCount() const noexcept override { return channel_count_; }
    void    update() noexcept override;
    bool    readChannel(uint8_t ch, StrainReading& out) const noexcept override;
    bool    isAllCalibrated() const noexcept override { return all_calibrated_; }

    /* 数据输入：支持 ISR 实时喂数或主循环主动拉取 */
    void feedRawSample(uint8_t ch, uint16_t raw_lsb) noexcept;
    bool pollRawSamples() noexcept;

    /* 校准、去皮、滤波调参与故障诊断 */
    bool calibrateChannel(uint8_t ch) noexcept;
    void tare(uint8_t ch) noexcept;
    void tareAll() noexcept;
    void checkErrors() noexcept;
    bool setFilterConfig(uint8_t ch, const StrainFilterConfig& cfg) noexcept;

    /* 单通道快捷查询 */
    uint16_t                  getRaw(uint8_t ch) const noexcept;
    uint16_t                  getFiltered(uint8_t ch) const noexcept;
    int16_t                   getNet(uint8_t ch) const noexcept;
    StrainError               getError(uint8_t ch) const noexcept;
    const StrainChannelState* getChannelState(uint8_t ch) const noexcept;

protected:
    StrainBridgeBase(const StrainHwOps_t& hw_ops,
                     void*                hw_ctx,
                     StrainChannelState*  channels,
                     uint8_t              channel_count,
                     uint32_t             settle_delay_ms) noexcept
        : hw_(hw_ops),
          ctx_(hw_ctx),
          channels_(channels),
          channel_count_(channel_count),
          settle_delay_ms_(settle_delay_ms)
    {
    }

    ~StrainBridgeBase() noexcept override = default;

private:
    void recomputeAllCalibrated() noexcept;

    const StrainHwOps_t& hw_;
    void*                ctx_{nullptr};
    StrainChannelState*  channels_{nullptr};
    uint8_t              channel_count_{0U};
    uint32_t             settle_delay_ms_{kDefaultSettleDelayMs};
    bool                 all_calibrated_{false};
};

/*! \brief 静态零堆多通道应变片电桥实例模板（由板卡主程序按需实例化） */
template <uint8_t kChannels = 4U>
class StrainBridge final : public StrainBridgeBase {
    static_assert(kChannels > 0U, "StrainBridge requires at least 1 channel");

public:
    explicit StrainBridge(const StrainHwOps_t& hw_ops,
                          void*                hw_ctx          = nullptr,
                          uint32_t             settle_delay_ms = kDefaultSettleDelayMs) noexcept
        : StrainBridgeBase(hw_ops, hw_ctx, storage_, kChannels, settle_delay_ms)
    {
    }

    ~StrainBridge() noexcept override = default;

private:
    StrainChannelState storage_[kChannels]{};
};

} // namespace sdk::strain
