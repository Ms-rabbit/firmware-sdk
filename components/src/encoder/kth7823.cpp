/*!
    \file       kth7823.cpp
    \brief      KTH7823 16-bit SPI 磁编码器驱动实现（含上电/运行断线消抖与跳变滤除）
*/
#include "sdk/encoder/kth7823.hpp"

namespace sdk::encoder {

namespace {

constexpr uint16_t kRawDisconnectHigh = 0xFFFFU;
constexpr uint16_t kRawStartupZero = 0x0000U;

/*! \brief 计算两个 16-bit 磁编原始值在 0..65535 圆周上的最短无符号角距 */
uint16_t absWrapDelta16(uint16_t a, uint16_t b) noexcept {
    const int16_t diff = static_cast<int16_t>(a - b);
    return (diff >= 0) ? static_cast<uint16_t>(diff) : static_cast<uint16_t>(-diff);
}

}  // namespace

/*! \brief 校验硬件表并初始化 KTH7823 实例状态 */
bool Kth7823::init() noexcept {
    if (!Kth7823Hw_IsValid(&hw_)) {
        initialized_ = false;
        return false;
    }

    if (hw_.init != nullptr && !hw_.init(ctx_)) {
        initialized_ = false;
        return false;
    }

    last_valid_raw_ = 0U;
    prev_raw_ = 0U;
    last_sample_ms_ = 0U;
    no_fb_cnt_ = 0U;
    disc_cnt_ = 0U;
    jump_cnt_ = 0U;
    fault_mask_ = 0U;
    first_sample_done_ = false;
    data_valid_ = false;
    initialized_ = true;
    return true;
}

/*! \brief 清除所有故障位与消抖计数器 */
void Kth7823::clearFault() noexcept {
    no_fb_cnt_ = 0U;
    disc_cnt_ = 0U;
    jump_cnt_ = 0U;
    fault_mask_ = 0U;
    data_valid_ = false;
    first_sample_done_ = false;
}

/*! \brief 执行一次 SPI 16-bit 采样，处理无应答、断线与异常跳变消抖 */
void Kth7823::poll(uint32_t now_ms) noexcept {
    if (!initialized_) {
        return;
    }

    const uint8_t threshold = (cfg_.fault_threshold == 0U) ? 1U : cfg_.fault_threshold;
    uint16_t raw = 0U;

    if (!hw_.transfer_u16(ctx_, 0x0000U, &raw)) {
        if (no_fb_cnt_ < 255U) {
            ++no_fb_cnt_;
        }
        if (no_fb_cnt_ >= threshold) {
            fault_mask_ |= static_cast<uint8_t>(Kth7823Fault::NoFeedback);
            data_valid_ = false;
        }
        return;
    }

    no_fb_cnt_ = 0U;
    fault_mask_ &= static_cast<uint8_t>(~static_cast<uint8_t>(Kth7823Fault::NoFeedback));

    /* 断线 (0xFFFF) 或上电阶段持续读回 0x0000 均纳入断线消抖计数，防止上电即断线永久盲区 */
    if ((raw == kRawDisconnectHigh) || (!first_sample_done_ && (raw == kRawStartupZero))) {
        if (disc_cnt_ < 255U) {
            ++disc_cnt_;
        }
        if (disc_cnt_ >= threshold) {
            fault_mask_ |= static_cast<uint8_t>(Kth7823Fault::Disconnect);
            data_valid_ = false;
        }
        return;
    }

    disc_cnt_ = 0U;
    fault_mask_ &= static_cast<uint8_t>(~static_cast<uint8_t>(Kth7823Fault::Disconnect));

    if (first_sample_done_) {
        const uint16_t delta_from_valid = absWrapDelta16(raw, last_valid_raw_);
        if (delta_from_valid > cfg_.max_step_jump_lsb) {
            const uint16_t delta_from_prev = absWrapDelta16(raw, prev_raw_);
            if (delta_from_prev <= cfg_.max_step_jump_lsb) {
                /* 连续两次稳定在新位置，判定为真实物理角位置同步 */
                jump_cnt_ = 0U;
                fault_mask_ &=
                    static_cast<uint8_t>(~static_cast<uint8_t>(Kth7823Fault::DataAbnormal));
            } else {
                prev_raw_ = raw;
                if (jump_cnt_ < 255U) {
                    ++jump_cnt_;
                }
                if (jump_cnt_ >= threshold) {
                    fault_mask_ |= static_cast<uint8_t>(Kth7823Fault::DataAbnormal);
                    data_valid_ = false;
                }
                return;
            }
        } else {
            jump_cnt_ = 0U;
            fault_mask_ &= static_cast<uint8_t>(~static_cast<uint8_t>(Kth7823Fault::DataAbnormal));
        }
    }

    prev_raw_ = raw;
    last_valid_raw_ = raw;
    last_sample_ms_ = now_ms;
    first_sample_done_ = true;
    data_valid_ = (fault_mask_ == 0U);
}

/*! \brief 将有效 16-bit 码值扣除零偏与方向后换算为微弧度 (urad) */
int32_t Kth7823::angleUrad() const noexcept {
    const int32_t signed_lsb =
        static_cast<int32_t>(static_cast<int16_t>(last_valid_raw_ - cfg_.zero_offset_lsb));
    const int32_t dir = (cfg_.direction_sign < 0) ? -1 : 1;
    const int64_t urad =
        (static_cast<int64_t>(signed_lsb) * static_cast<int64_t>(dir) * kPi2Urad) / 65536LL;
    return static_cast<int32_t>(urad);
}

/*! \brief 将有效 16-bit 码值扣除零偏与方向后换算为角度 (deg) */
float Kth7823::angleDeg() const noexcept {
    const int32_t signed_lsb =
        static_cast<int32_t>(static_cast<int16_t>(last_valid_raw_ - cfg_.zero_offset_lsb));
    const float dir = (cfg_.direction_sign < 0) ? -1.0f : 1.0f;
    return (static_cast<float>(signed_lsb) * 360.0f / 65536.0f) * dir;
}

/*! \brief 输出最新有效编码器读数（未完成首次采样或存在故障时返回 false） */
bool Kth7823::read(EncoderReading &out) const noexcept {
    if (!initialized_ || !first_sample_done_ || !data_valid_) {
        out.valid = false;
        return false;
    }

    out.position_urad = angleUrad();
    out.velocity_urad_s = 0;
    out.timestamp_ms = last_sample_ms_;
    out.valid = true;
    return true;
}

}  // namespace sdk::encoder
