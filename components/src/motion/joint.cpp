/*!
    \file       joint.cpp
    \brief      关节运动学与编码器融合实现（纯领域、零 I/O）
*/

#include "sdk/motion/joint.hpp"
#include "plat/base/time_wrap.hpp"
#include <cmath>
#include <cstdint>

namespace sdk::motion {

namespace {

int32_t saturateI64ToI32(int64_t v) noexcept {
    if (v > static_cast<int64_t>(INT32_MAX)) {
        return INT32_MAX;
    }
    if (v < static_cast<int64_t>(INT32_MIN)) {
        return INT32_MIN;
    }
    return static_cast<int32_t>(v);
}

int32_t clampI32(int32_t v, int32_t lo, int32_t hi) noexcept {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

/*! \brief 单圈周期最短角差回绕到 [-full_scale/2, +full_scale/2)；full_scale == 0 时原样返回 */
int32_t wrapEncoderDiff(int32_t diff, int32_t full_scale) noexcept {
    if (full_scale <= 0) {
        return diff;
    }
    const int64_t fs = static_cast<int64_t>(full_scale);
    const int64_t half = fs / 2;
    int64_t d = static_cast<int64_t>(diff) % fs;
    if (d >= half) {
        d -= fs;
    } else if (d < -half) {
        d += fs;
    }
    return static_cast<int32_t>(d);
}

bool isValidConfig(const JointConfig &cfg) noexcept {
    if ((cfg.direction != 1) && (cfg.direction != -1)) {
        return false;
    }
    if (!std::isfinite(cfg.gear_ratio) || !(cfg.gear_ratio > 0.0f)) {
        return false;
    }
    if (cfg.encoder_full_scale_urad < 0) {
        return false;
    }
    if (cfg.soft_min_urad >= cfg.soft_max_urad) {
        return false;
    }
    if ((cfg.max_velocity_urad_s <= 0) || (cfg.max_torque_unm <= 0)) {
        return false;
    }
    if (!std::isfinite(cfg.torque_constant_unm_per_ma) || (cfg.torque_constant_unm_per_ma < 0.0f)) {
        return false;
    }
    return true;
}

JointFault evaluateFault(bool fb_valid, bool calibrated, int32_t angle_urad,
                         const JointConfig &cfg) noexcept {
    if (!fb_valid) {
        return JointFault::SensorTimeout;
    }
    if (!calibrated) {
        return JointFault::NotCalibrated;
    }
    if ((angle_urad < cfg.soft_min_urad) || (angle_urad > cfg.soft_max_urad)) {
        return JointFault::SoftLimitReached;
    }
    return JointFault::None;
}

}  // namespace

Joint::Joint(const JointConfig &cfg) noexcept {
    (void)setConfig(cfg);
}

bool Joint::setConfig(const JointConfig &cfg) noexcept {
    if (!isValidConfig(cfg)) {
        return false;
    }
    const bool frame_changed = (cfg.direction != cfg_.direction) ||
                               (cfg.use_external_encoder != cfg_.use_external_encoder);
    cfg_ = cfg;
    if (frame_changed) {
        calibrated_ = false;
        zero_offset_urad_ = 0;
        offset_motor_joint_ = 0;
        motor_offset_locked_ = false;
        state_.calibrated = false;
    }
    return true;
}

bool Joint::setDirection(int8_t dir) noexcept {
    if ((dir != 1) && (dir != -1)) {
        return false;
    }
    if (dir == cfg_.direction) {
        return true;
    }
    cfg_.direction = dir;
    calibrated_ = false;
    zero_offset_urad_ = 0;
    offset_motor_joint_ = 0;
    motor_offset_locked_ = false;
    state_.calibrated = false;
    return true;
}

bool Joint::calibrateZeroAtCurrentPosition() noexcept {
    if (cfg_.use_external_encoder) {
        if (!encoder_ever_seen_ || !state_.encoder_valid) {
            return false;
        }
        zero_offset_urad_ = last_enc_urad_;
        offset_motor_joint_ = state_.motor.angle_urad;
        motor_offset_locked_ = state_.motor.online;
    } else {
        if (!motor_seen_ || !state_.motor.online) {
            return false;
        }
        zero_offset_urad_ = 0;
        offset_motor_joint_ = state_.motor.angle_urad;
        motor_offset_locked_ = true;
    }

    calibrated_ = true;
    state_.calibrated = true;
    state_.angle_urad = 0;
    state_.fault = evaluateFault(state_.encoder_valid, true, 0, cfg_);
    return true;
}

void Joint::reset() noexcept {
    calibrated_ = false;
    encoder_ever_seen_ = false;
    motor_offset_locked_ = false;
    motor_seen_ = false;
    zero_offset_urad_ = 0;
    offset_motor_joint_ = 0;
    last_enc_urad_ = 0;
    state_ = JointState{};
}

JointState Joint::update(uint32_t now_ms, const sdk::encoder::EncoderReading &enc,
                         const sdk::motor::MotorState &motor) noexcept {
    motor_seen_ = true;

    int32_t joint_urad = 0;
    int32_t joint_vel = 0;
    bool fb_valid = false;

    const float dir_f = static_cast<float>(cfg_.direction);

    if (!cfg_.use_external_encoder) {
        /* 纯电机轴模式：完全基于电机内部编码器 */
        if (!calibrated_ && !motor_offset_locked_) {
            offset_motor_joint_ = motor.angle_urad;
            if (motor.online) {
                motor_offset_locked_ = true;
            }
        }
        fb_valid = motor.online;

        const int64_t delta_motor =
            static_cast<int64_t>(motor.angle_urad) - static_cast<int64_t>(offset_motor_joint_);
        joint_urad =
            detail::roundFloatToI32((static_cast<float>(delta_motor) / cfg_.gear_ratio) * dir_f);
        joint_vel = detail::roundFloatToI32(
            (static_cast<float>(motor.velocity_urad_s) / cfg_.gear_ratio) * dir_f);
    } else {
        /* 双编码器轴模式：外部编码器主导 + 电机内部编码器降级 / 开环相对基准 */
        if (enc.valid) {
            encoder_ever_seen_ = true;
            last_enc_urad_ = enc.position_urad;
        }

        const bool fresh = enc.valid && (plat::base::elapsedSince(now_ms, enc.timestamp_ms) <=
                                         cfg_.encoder_timeout_ms);
        fb_valid = fresh;

        if (calibrated_) {
            if (fresh) {
                const int32_t wrapped_diff = wrapEncoderDiff(last_enc_urad_ - zero_offset_urad_,
                                                             cfg_.encoder_full_scale_urad);
                joint_urad = static_cast<int32_t>(cfg_.direction) * wrapped_diff;
                joint_vel = static_cast<int32_t>(cfg_.direction) * enc.velocity_urad_s;

                /* 持续同步电机-关节基准偏置，保持与下行及掉线降级严格互逆 */
                const int32_t motor_eq = detail::roundFloatToI32(static_cast<float>(joint_urad) *
                                                                 cfg_.gear_ratio * dir_f);
                offset_motor_joint_ = saturateI64ToI32(static_cast<int64_t>(motor.angle_urad) -
                                                       static_cast<int64_t>(motor_eq));
                if (motor.online) {
                    motor_offset_locked_ = true;
                }
            } else {
                /* 外部编码器超时：无缝降级至电机内部编码器估算 */
                const int64_t delta_motor = static_cast<int64_t>(motor.angle_urad) -
                                            static_cast<int64_t>(offset_motor_joint_);
                joint_urad = detail::roundFloatToI32(
                    (static_cast<float>(delta_motor) / cfg_.gear_ratio) * dir_f);
                joint_vel = detail::roundFloatToI32(
                    (static_cast<float>(motor.velocity_urad_s) / cfg_.gear_ratio) * dir_f);
            }
        } else {
            /* 未标定阶段：以首次在线电机位置作为临时开环零点，支持安全开环位置控制 */
            if (!motor_offset_locked_) {
                offset_motor_joint_ = motor.angle_urad;
                if (motor.online) {
                    motor_offset_locked_ = true;
                }
            }
            const int64_t delta_motor =
                static_cast<int64_t>(motor.angle_urad) - static_cast<int64_t>(offset_motor_joint_);
            joint_urad = detail::roundFloatToI32(
                (static_cast<float>(delta_motor) / cfg_.gear_ratio) * dir_f);
            joint_vel =
                fresh ? (static_cast<int32_t>(cfg_.direction) * enc.velocity_urad_s)
                      : detail::roundFloatToI32(
                            (static_cast<float>(motor.velocity_urad_s) / cfg_.gear_ratio) * dir_f);
        }
    }

    int32_t torque = 0;
    if (cfg_.torque_constant_unm_per_ma > 0.0f) {
        torque = detail::roundFloatToI32(dir_f * static_cast<float>(motor.current_ma) *
                                         cfg_.torque_constant_unm_per_ma * cfg_.gear_ratio);
    }

    state_.angle_urad = joint_urad;
    state_.velocity_urad_s = joint_vel;
    state_.torque_unm = torque;
    state_.timestamp_ms = now_ms;
    state_.encoder_valid = fb_valid;
    state_.calibrated = calibrated_;
    state_.fault = evaluateFault(fb_valid, calibrated_, joint_urad, cfg_);
    state_.motor = motor;
    return state_;
}

bool Joint::toMotorCommand(const JointCommand &cmd, sdk::motor::Command &out) const noexcept {
    out = sdk::motor::Command{};
    const float dir_f = static_cast<float>(cfg_.direction);

    switch (cmd.mode) {
        case JointMode::Position: {
            const int32_t clamped = clampToSoftLimits(cmd.position_urad);
            const int32_t motor_eq =
                detail::roundFloatToI32(static_cast<float>(clamped) * dir_f * cfg_.gear_ratio);
            out.mode = sdk::motor::ControlMode::Position;
            out.position_urad = saturateI64ToI32(static_cast<int64_t>(offset_motor_joint_) +
                                                 static_cast<int64_t>(motor_eq));
            out.deadline_ms = cmd.deadline_ms;
            return true;
        }
        case JointMode::Velocity: {
            const int32_t clamped_vel =
                clampI32(cmd.velocity_urad_s, -cfg_.max_velocity_urad_s, cfg_.max_velocity_urad_s);
            out.mode = sdk::motor::ControlMode::Velocity;
            out.velocity_urad_s =
                detail::roundFloatToI32(static_cast<float>(clamped_vel) * dir_f * cfg_.gear_ratio);
            out.deadline_ms = cmd.deadline_ms;
            return true;
        }
        case JointMode::Torque: {
            if (!supportsTorque()) {
                return false;
            }
            const int32_t clamped_torque =
                clampI32(cmd.torque_unm, -cfg_.max_torque_unm, cfg_.max_torque_unm);
            out.mode = sdk::motor::ControlMode::Current;
            out.current_ma =
                detail::roundFloatToI32(dir_f * static_cast<float>(clamped_torque) /
                                        (cfg_.torque_constant_unm_per_ma * cfg_.gear_ratio));
            out.deadline_ms = cmd.deadline_ms;
            return true;
        }
        default:
            return false;
    }
}

int32_t Joint::clampToSoftLimits(int32_t position_urad) const noexcept {
    return clampI32(position_urad, cfg_.soft_min_urad, cfg_.soft_max_urad);
}

}  // namespace sdk::motion
