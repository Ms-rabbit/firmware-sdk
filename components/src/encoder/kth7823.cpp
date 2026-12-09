#include "sdk/encoder/kth7823.hpp"

namespace sdk::encoder {

namespace {

constexpr uint16_t kRawDisconnectHigh = 0xFFFFU;
constexpr uint16_t kRawStartupZero    = 0x0000U;

uint16_t absWrapDelta16(uint16_t a, uint16_t b) noexcept
{
    const int16_t diff = static_cast<int16_t>(a - b);
    return (diff >= 0) ? static_cast<uint16_t>(diff) : static_cast<uint16_t>(-diff);
}

} // namespace

bool Kth7823::init() noexcept
{
    if (!Kth7823Hw_IsValid(&hw_)) {
        initialized_ = false;
        return false;
    }

    if (hw_.init != nullptr && !hw_.init(ctx_)) {
        initialized_ = false;
        return false;
    }

    last_valid_raw_    = 0U;
    prev_raw_          = 0U;
    last_sample_ms_    = 0U;
    no_fb_cnt_         = 0U;
    disc_cnt_          = 0U;
    jump_cnt_          = 0U;
    fault_mask_        = 0U;
    first_sample_done_ = false;
    data_valid_        = false;
    initialized_       = true;
    return true;
}

void Kth7823::clearFault() noexcept
{
    no_fb_cnt_  = 0U;
    disc_cnt_   = 0U;
    jump_cnt_   = 0U;
    fault_mask_ = 0U;
}

void Kth7823::poll(uint32_t now_ms) noexcept
{
    if (!initialized_) {
        return;
    }

    const uint8_t threshold = (cfg_.fault_threshold == 0U) ? 1U : cfg_.fault_threshold;
    uint16_t      raw       = 0U;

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

    /* 上电未就绪暂态忽略 (0x0000 / 0xFFFF) */
    if (!first_sample_done_ && (raw == kRawStartupZero || raw == kRawDisconnectHigh)) {
        return;
    }

    if (raw == kRawDisconnectHigh) {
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
                fault_mask_ &= static_cast<uint8_t>(~static_cast<uint8_t>(Kth7823Fault::DataAbnormal));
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

    prev_raw_          = raw;
    last_valid_raw_    = raw;
    last_sample_ms_    = now_ms;
    first_sample_done_ = true;
    data_valid_        = (fault_mask_ == 0U);
}

int32_t Kth7823::angleUrad() const noexcept
{
    const int32_t signed_lsb = static_cast<int32_t>(static_cast<int16_t>(last_valid_raw_ - cfg_.zero_offset_lsb));
    const int32_t dir        = (cfg_.direction_sign < 0) ? -1 : 1;
    const int64_t urad       = (static_cast<int64_t>(signed_lsb) * static_cast<int64_t>(dir) * kPi2Urad) / 65536LL;
    return static_cast<int32_t>(urad);
}

float Kth7823::angleDeg() const noexcept
{
    const int32_t signed_lsb = static_cast<int32_t>(static_cast<int16_t>(last_valid_raw_ - cfg_.zero_offset_lsb));
    const float   dir        = (cfg_.direction_sign < 0) ? -1.0f : 1.0f;
    return (static_cast<float>(signed_lsb) * 360.0f / 65536.0f) * dir;
}

bool Kth7823::read(EncoderReading& out) const noexcept
{
    if (!initialized_ || !first_sample_done_ || !data_valid_) {
        out.valid = false;
        return false;
    }

    out.position_urad   = angleUrad();
    out.velocity_urad_s = 0;
    out.timestamp_ms    = last_sample_ms_;
    out.valid           = true;
    return true;
}

} // namespace sdk::encoder
