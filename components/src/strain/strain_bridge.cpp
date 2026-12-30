/*!
    \file       strain_bridge.cpp
    \brief      多通道电桥应变片纯 C++17 核心实现（内置 1D 标量卡尔曼滤波与二分调零）
*/
#include "sdk/strain/strain_bridge.hpp"

namespace sdk::strain {

void StrainBridgeBase::recomputeAllCalibrated() noexcept {
    if ((channels_ == nullptr) || (channel_count_ == 0U)) {
        all_calibrated_ = false;
        return;
    }
    bool all_ok = true;
    for (uint8_t i = 0U; i < channel_count_; ++i) {
        if (!channels_[i].is_calibrated) {
            all_ok = false;
            break;
        }
    }
    all_calibrated_ = all_ok;
}

bool StrainBridgeBase::init(bool auto_calibrate) noexcept {
    all_calibrated_ = false;
    if ((channels_ == nullptr) || (channel_count_ == 0U) || !StrainHw_IsValid(&hw_)) {
        return false;
    }

    const bool hw_ok = (hw_.init != nullptr) ? hw_.init(ctx_) : true;

    for (uint8_t i = 0U; i < channel_count_; ++i) {
        StrainChannelState &ch = channels_[i];
        ch.id = i;
        ch.raw_value = kAdcMidLsb;
        ch.filter_value = kAdcMidLsb;
        ch.dac_value = kAdcMidLsb;
        ch.offset = kAdcMidLsb;
        ch.net_value = 0;
        ch.is_calibrated = false;
        ch.error = hw_ok ? StrainError::Uncalibrated : StrainError::Hardware;
        ch.filter_cfg = StrainFilterConfig{};
        ch.kf_x = static_cast<float>(kAdcMidLsb);
        ch.kf_p = 1.0f;
        ch.mid_stuck_cnt = 0U;
        ch.flat_cnt = 0U;
        ch.prev_raw = 0xFFFFU;
    }

    if (!hw_ok) {
        return false;
    }

    if (auto_calibrate) {
        for (uint8_t i = 0U; i < channel_count_; ++i) {
            (void)calibrateChannel(i);
            hw_.delay_ms(ctx_, settle_delay_ms_);
        }
        recomputeAllCalibrated();
    }

    return true;
}

void StrainBridgeBase::feedRawSample(uint8_t ch, uint16_t raw_lsb) noexcept {
    if ((channels_ != nullptr) && (ch < channel_count_)) {
        channels_[ch].raw_value = raw_lsb;
    }
}

bool StrainBridgeBase::pollRawSamples() noexcept {
    if ((channels_ == nullptr) || !StrainHw_IsValid(&hw_)) {
        return false;
    }
    bool all_ok = true;
    for (uint8_t i = 0U; i < channel_count_; ++i) {
        uint16_t raw = 0U;
        if (hw_.get_raw_adc(ctx_, i, &raw)) {
            channels_[i].raw_value = raw;
        } else {
            channels_[i].error = StrainError::Hardware;
            all_ok = false;
        }
    }
    return all_ok;
}

void StrainBridgeBase::update() noexcept {
    if (channels_ == nullptr) {
        return;
    }

    for (uint8_t i = 0U; i < channel_count_; ++i) {
        StrainChannelState &ch = channels_[i];
        const float z = static_cast<float>(ch.raw_value);
        const float q = (ch.filter_cfg.q >= 0.0f) ? ch.filter_cfg.q : 0.0f;
        const float r = (ch.filter_cfg.r > 0.0f) ? ch.filter_cfg.r : 0.0001f;

        /* 1D 标量卡尔曼滤波 (与 1x1 F=1, H=1 EKF 数学严格等价) */
        const float p_pred = ch.kf_p + q;
        const float denom = p_pred + r;
        if (denom > 0.0f) {
            const float gain = p_pred / denom;
            ch.kf_x += gain * (z - ch.kf_x);
            ch.kf_p = (1.0f - gain) * p_pred;
        }

        if (ch.kf_x < 0.0f) {
            ch.kf_x = 0.0f;
        } else if (ch.kf_x > static_cast<float>(kAdcMaxLsb)) {
            ch.kf_x = static_cast<float>(kAdcMaxLsb);
        }

        ch.filter_value = static_cast<uint16_t>(ch.kf_x);
        ch.net_value = static_cast<int16_t>(static_cast<int32_t>(ch.filter_value) -
                                            static_cast<int32_t>(ch.offset));
    }
}

bool StrainBridgeBase::calibrateChannel(uint8_t ch_idx) noexcept {
    if ((channels_ == nullptr) || (ch_idx >= channel_count_) || !StrainHw_IsValid(&hw_)) {
        return false;
    }

    StrainChannelState &ch = channels_[ch_idx];
    uint32_t dac_lo = 0U;
    uint32_t dac_hi = kAdcMaxLsb;
    uint32_t dac_mid = kAdcMidLsb;
    uint32_t best_dac = kAdcMidLsb;
    uint32_t last_dac = kAdcMidLsb;
    uint32_t min_diff = static_cast<uint32_t>(kAdcMaxLsb) + 1U;
    uint16_t best_adc = kAdcMidLsb;

    for (uint8_t step = 0U; step < kCalibrationSteps; ++step) {
        last_dac = dac_mid;
        ch.dac_value = static_cast<uint16_t>(dac_mid);
        if (!hw_.set_dac_bias(ctx_, ch_idx, static_cast<uint16_t>(dac_mid))) {
            ch.is_calibrated = false;
            ch.error = StrainError::Hardware;
            recomputeAllCalibrated();
            return false;
        }

        hw_.delay_ms(ctx_, settle_delay_ms_);

        uint16_t current_adc = 0U;
        if (!hw_.get_raw_adc(ctx_, ch_idx, &current_adc)) {
            current_adc = ch.raw_value;
        } else {
            ch.raw_value = current_adc;
        }

        const uint32_t diff = (current_adc > kAdcMidLsb)
                                  ? static_cast<uint32_t>(current_adc - kAdcMidLsb)
                                  : static_cast<uint32_t>(kAdcMidLsb - current_adc);
        if (diff < min_diff) {
            min_diff = diff;
            best_dac = dac_mid;
            best_adc = current_adc;
        }

        if (current_adc > kAdcMidLsb) {
            dac_lo = dac_mid;
        } else {
            dac_hi = dac_mid;
        }
        dac_mid = (dac_lo + dac_hi) / 2U;
    }

    ch.dac_value = static_cast<uint16_t>(best_dac);
    if (!hw_.set_dac_bias(ctx_, ch_idx, static_cast<uint16_t>(best_dac))) {
        ch.is_calibrated = false;
        ch.error = StrainError::Hardware;
        recomputeAllCalibrated();
        return false;
    }

    if (best_dac != last_dac) {
        hw_.delay_ms(ctx_, settle_delay_ms_);
        uint16_t settled_adc = 0U;
        if (hw_.get_raw_adc(ctx_, ch_idx, &settled_adc)) {
            best_adc = settled_adc;
            ch.raw_value = settled_adc;
        }
    }

    ch.is_calibrated = true;
    ch.kf_x = static_cast<float>(best_adc);
    ch.kf_p = 1.0f;
    ch.filter_value = best_adc;
    ch.offset = best_adc;
    ch.net_value = 0;
    ch.error = StrainError::None;
    recomputeAllCalibrated();
    return true;
}

void StrainBridgeBase::tare(uint8_t ch) noexcept {
    if ((channels_ != nullptr) && (ch < channel_count_)) {
        channels_[ch].offset = channels_[ch].filter_value;
        channels_[ch].net_value = 0;
    }
}

void StrainBridgeBase::tareAll() noexcept {
    for (uint8_t i = 0U; i < channel_count_; ++i) {
        tare(i);
    }
}

void StrainBridgeBase::checkErrors() noexcept {
    if (channels_ == nullptr) {
        return;
    }
    for (uint8_t i = 0U; i < channel_count_; ++i) {
        StrainChannelState &ch = channels_[i];
        const uint16_t raw = ch.raw_value;
        if (raw == kAdcMidLsb) {
            if (ch.mid_stuck_cnt < kMidStuckDebounceCnt) {
                ++ch.mid_stuck_cnt;
            }
        } else {
            ch.mid_stuck_cnt = 0U;
        }
        if (raw == ch.prev_raw) {
            if (ch.flat_cnt < kFlatlineDebounceCnt) {
                ++ch.flat_cnt;
            }
        } else {
            ch.flat_cnt = 0U;
            ch.prev_raw = raw;
        }

        if (raw <= kUnderflowThreshold) {
            ch.error = StrainError::Underflow;
        } else if (raw >= kOverflowThreshold) {
            ch.error = StrainError::Overflow;
        } else if ((ch.mid_stuck_cnt >= kMidStuckDebounceCnt) ||
                   (ch.flat_cnt >= kFlatlineDebounceCnt)) {
            ch.error = StrainError::Hardware;
        } else if (!ch.is_calibrated) {
            ch.error = StrainError::Uncalibrated;
        } else {
            ch.error = StrainError::None;
        }
    }
}

bool StrainBridgeBase::setFilterConfig(uint8_t ch, const StrainFilterConfig &cfg) noexcept {
    if ((channels_ == nullptr) || (ch >= channel_count_) || (cfg.q < 0.0f) || (cfg.r <= 0.0f)) {
        return false;
    }
    channels_[ch].filter_cfg = cfg;
    return true;
}

bool StrainBridgeBase::readChannel(uint8_t ch, StrainReading &out) const noexcept {
    if ((channels_ == nullptr) || (ch >= channel_count_)) {
        return false;
    }
    const StrainChannelState &st = channels_[ch];
    out.raw_lsb = st.raw_value;
    out.filtered_lsb = st.filter_value;
    out.dac_bias_lsb = st.dac_value;
    out.tare_offset_lsb = st.offset;
    out.net_lsb = st.net_value;
    out.calibrated = st.is_calibrated;
    out.error = st.error;
    return true;
}

uint16_t StrainBridgeBase::getRaw(uint8_t ch) const noexcept {
    return ((channels_ != nullptr) && (ch < channel_count_)) ? channels_[ch].raw_value : 0U;
}

uint16_t StrainBridgeBase::getFiltered(uint8_t ch) const noexcept {
    return ((channels_ != nullptr) && (ch < channel_count_)) ? channels_[ch].filter_value : 0U;
}

int16_t StrainBridgeBase::getNet(uint8_t ch) const noexcept {
    return ((channels_ != nullptr) && (ch < channel_count_)) ? channels_[ch].net_value : 0;
}

StrainError StrainBridgeBase::getError(uint8_t ch) const noexcept {
    return ((channels_ != nullptr) && (ch < channel_count_)) ? channels_[ch].error
                                                             : StrainError::None;
}

const StrainChannelState *StrainBridgeBase::getChannelState(uint8_t ch) const noexcept {
    return ((channels_ != nullptr) && (ch < channel_count_)) ? &channels_[ch] : nullptr;
}

}  // namespace sdk::strain
