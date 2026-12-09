/*!
    \file       kth7823.hpp
    \brief      KTH7823 16-bit SPI 磁编码器纯 C++17 多实例驱动类
    \details    1. 统一收口弯曲指板与摆动指板共用编码器逻辑，零库内全局实例；
                2. 内置断线 (0xFFFF) 消抖、无应答统计、单步异常跳变滤除与零点偏置归一化；
                3. 实现 sdk::encoder::IEncoder 接口，可直接接入 sdk::motion::Joint。
*/
#pragma once

#include "sdk/encoder/encoder.hpp"
#include "sdk/encoder/kth7823_hw.h"
#include <cstdint>

namespace sdk::encoder {

/*! \brief KTH7823 故障位掩码 */
enum class Kth7823Fault : uint8_t {
    None         = 0x00U,
    NoFeedback   = 0x01U, /*!< SPI 传输连续失败 */
    Disconnect   = 0x02U, /*!< MISO 悬空持续读回 0xFFFF */
    DataAbnormal = 0x04U, /*!< 角度单步物理不可能跳变 */
};

struct Kth7823Config {
    uint16_t zero_offset_lsb{0U};       /*!< 机械零点偏置 (0..65535) */
    int8_t   direction_sign{1};         /*!< 方向符号 (+1 或 -1) */
    uint8_t  fault_threshold{5U};       /*!< 连续异常触发故障的次数阈值 */
    uint16_t max_step_jump_lsb{16384U}; /*!< 允许的最大单步跳变 (默认 90° = 16384 LSB) */
};

class Kth7823 final : public IEncoder {
public:
    static constexpr int64_t kPi2Urad = 6283185LL;

    explicit Kth7823(const Kth7823HwOps_t& hw_ops,
                     void*                 hw_ctx = nullptr,
                     const Kth7823Config&  cfg    = Kth7823Config{}) noexcept
        : hw_(hw_ops),
          ctx_(hw_ctx),
          cfg_(cfg)
    {
    }

    ~Kth7823() noexcept override = default;

    Kth7823(const Kth7823&)            = delete;
    Kth7823& operator=(const Kth7823&) = delete;
    Kth7823(Kth7823&&)                 = delete;
    Kth7823& operator=(Kth7823&&)      = delete;

    /* 1. IEncoder 接口实现 */
    bool init() noexcept override;
    void poll(uint32_t now_ms) noexcept override;
    bool read(EncoderReading& out) const noexcept override;
    bool isOnline() const noexcept override { return (fault_mask_ == 0U) && initialized_; }

    /* 2. 配置与标零接口 */
    void     setZeroOffset(uint16_t offset_lsb) noexcept { cfg_.zero_offset_lsb = offset_lsb; }
    uint16_t zeroOffset() const noexcept { return cfg_.zero_offset_lsb; }
    void     clearFault() noexcept;

    /* 3. 状态查询 */
    uint16_t rawAngleLsb() const noexcept { return last_valid_raw_; }
    float    angleDeg() const noexcept;
    int32_t  angleUrad() const noexcept;
    uint8_t  faultMask() const noexcept { return fault_mask_; }

private:
    const Kth7823HwOps_t& hw_;
    void*                 ctx_{nullptr};
    Kth7823Config         cfg_{};

    uint16_t last_valid_raw_{0U};
    uint16_t prev_raw_{0U};
    uint32_t last_sample_ms_{0U};
    uint8_t  no_fb_cnt_{0U};
    uint8_t  disc_cnt_{0U};
    uint8_t  jump_cnt_{0U};
    uint8_t  fault_mask_{0U};
    bool     initialized_{false};
    bool     first_sample_done_{false};
    bool     data_valid_{false};
};

} // namespace sdk::encoder
