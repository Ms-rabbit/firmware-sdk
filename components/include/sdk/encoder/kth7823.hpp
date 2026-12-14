/*!
    \file       kth7823.hpp
    \brief      KTH7823 16-bit SPI 磁编码器纯 C++17 多实例驱动类
    \details    1. 纯多实例无状态设计，零库内全局单例，支持单 MCU 挂载多路磁编码器；
                2. 内置断线 (0xFFFF / 上电持久 0x0000) 消抖、无应答统计、单步异常跳变滤除与零点偏置归一化；
                3. 实现 sdk::encoder::IEncoder 接口，可直接接入 sdk::motion::Joint。
*/
#pragma once

#include "sdk/encoder/encoder.hpp"
#include "sdk/encoder/kth7823_hw.h"
#include <cstdint>

namespace sdk::encoder {

/*! \brief KTH7823 故障位掩码 */
enum class Kth7823Fault : uint8_t {
    None = 0x00U,
    NoFeedback = 0x01U, /*!< SPI 传输连续失败 */
    Disconnect = 0x02U, /*!< MISO 悬空持续读回 0xFFFF 或上电持续无有效数据 */
    DataAbnormal = 0x04U, /*!< 角度单步物理不可能跳变 */
};

struct Kth7823Config {
    uint16_t zero_offset_lsb{0U}; /*!< 机械零点偏置 (0..65535) */
    int8_t direction_sign{1}; /*!< 方向符号 (+1 或 -1) */
    uint8_t fault_threshold{5U}; /*!< 连续异常触发故障的次数阈值 */
    uint16_t max_step_jump_lsb{16384U}; /*!< 允许的最大单步跳变 (默认 90° = 16384 LSB) */
};

class Kth7823 final : public IEncoder {
   public:
    static constexpr int64_t kPi2Urad = 6283185LL;

    explicit Kth7823(const Kth7823HwOps_t &hw_ops, void *hw_ctx = nullptr,
                     const Kth7823Config &cfg = Kth7823Config{}) noexcept
        : hw_(hw_ops), ctx_(hw_ctx), cfg_(cfg) {}

    ~Kth7823() noexcept override = default;

    Kth7823(const Kth7823 &) = delete;
    Kth7823 &operator=(const Kth7823 &) = delete;
    Kth7823(Kth7823 &&) = delete;
    Kth7823 &operator=(Kth7823 &&) = delete;

    /* 1. IEncoder 接口实现 */
    /*! \brief 校验硬件操作表并初始化 KTH7823 驱动状态（复位故障计数与采样标志） */
    bool init() noexcept override;
    /*! \brief 执行一次 16-bit SPI 采样，更新断线/无应答/异常跳变消抖状态 */
    void poll(uint32_t now_ms) noexcept override;
    /*! \brief 读取最新归一化编码器读数（仅在首次有效采样且无故障时返回 true） */
    bool read(EncoderReading &out) const noexcept override;
    /*! \brief 查询编码器是否在线（须已初始化、已完成首次有效采样且无活动故障） */
    bool isOnline() const noexcept override {
        return initialized_ && first_sample_done_ && (fault_mask_ == 0U);
    }

    /* 2. 配置与标零接口 */
    /*! \brief 在线更新机械零点偏置 (0..65535 LSB) */
    void setZeroOffset(uint16_t offset_lsb) noexcept { cfg_.zero_offset_lsb = offset_lsb; }
    /*! \brief 获取当前机械零点偏置 (LSB) */
    uint16_t zeroOffset() const noexcept { return cfg_.zero_offset_lsb; }
    /*! \brief 在线更新角度方向符号 (+1 正向，-1 反向) */
    void setDirectionSign(int8_t sign) noexcept { cfg_.direction_sign = (sign < 0) ? -1 : 1; }
    /*! \brief 获取当前角度方向符号 (+1 或 -1) */
    int8_t directionSign() const noexcept { return cfg_.direction_sign; }
    /*! \brief 清除故障位掩码与消抖计数器 */
    void clearFault() noexcept;

    /* 3. 状态查询 */
    /*! \brief 获取最近一次有效采样的原始 16-bit 码值 */
    uint16_t rawAngleLsb() const noexcept { return last_valid_raw_; }
    /*! \brief 获取扣除零偏与方向后的相对角度（单位：度，范围 [-180, +180)） */
    float angleDeg() const noexcept;
    /*! \brief 获取扣除零偏与方向后的相对角度（单位：微弧度 urad） */
    int32_t angleUrad() const noexcept;
    /*! \brief 获取当前故障位掩码（Kth7823Fault 按位或） */
    uint8_t faultMask() const noexcept { return fault_mask_; }

   private:
    const Kth7823HwOps_t &hw_;
    void *ctx_{nullptr};
    Kth7823Config cfg_{};

    uint16_t last_valid_raw_{0U};
    uint16_t prev_raw_{0U};
    uint32_t last_sample_ms_{0U};
    uint8_t no_fb_cnt_{0U};
    uint8_t disc_cnt_{0U};
    uint8_t jump_cnt_{0U};
    uint8_t fault_mask_{0U};
    bool initialized_{false};
    bool first_sample_done_{false};
    bool data_valid_{false};
};

}  // namespace sdk::encoder
