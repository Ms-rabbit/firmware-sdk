/*!
    \file       joint_controller.cpp
    \brief      关节外环控制器实现（纯领域、deg / 关节侧 rpm 内部单位）
*/

#include "sdk/motion/joint_controller.hpp"
#include "plat/base/time_wrap.hpp"
#include <cmath>

namespace sdk::motion {

float JointController::clampFloat(float v, float lo, float hi) noexcept
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

bool JointController::validateConfig(const JointControllerConfig& cfg) noexcept
{
    const float vals[] = {
        cfg.kp,
        cfg.ki,
        cfg.kd,
        cfg.d_filter_alpha,
        cfg.soft_min_deg,
        cfg.soft_max_deg,
        cfg.max_slew_deg_per_s,
        cfg.deadband_deg,
        cfg.max_trim_deg,
        cfg.max_velocity_rpm,
        cfg.current_limit_ma,
    };
    for (float x : vals) {
        if (!std::isfinite(x)) {
            return false;
        }
    }
    if ((cfg.mode != JointControllerMode::PositionTrim) && (cfg.mode != JointControllerMode::VelocityCascade)) {
        return false;
    }
    if (cfg.soft_min_deg >= cfg.soft_max_deg) {
        return false;
    }
    if ((cfg.kp < 0.0f) || (cfg.ki < 0.0f) || (cfg.kd < 0.0f)) {
        return false;
    }
    if ((cfg.d_filter_alpha <= 0.0f) || (cfg.d_filter_alpha > 1.0f)) {
        return false;
    }
    if ((cfg.max_slew_deg_per_s < 0.0f) || (cfg.deadband_deg < 0.0f) || (cfg.max_trim_deg < 0.0f) ||
        (cfg.max_velocity_rpm < 0.0f) || (cfg.current_limit_ma < 0.0f)) {
        return false;
    }
    if (cfg.max_dt_ms == 0U) {
        return false;
    }
    return true;
}

bool JointController::init(const JointControllerConfig& cfg) noexcept
{
    if (!validateConfig(cfg)) {
        return false;
    }
    cfg_         = cfg;
    initialized_ = true;
    reset();
    return true;
}

bool JointController::updateConfig(const JointControllerConfig& cfg) noexcept
{
    if (!validateConfig(cfg)) {
        return false;
    }
    const bool mode_changed = (cfg.mode != cfg_.mode);
    cfg_                    = cfg;
    hold_deg_               = clampFloat(hold_deg_, cfg_.soft_min_deg, cfg_.soft_max_deg);
    ref_deg_                = clampFloat(ref_deg_, cfg_.soft_min_deg, cfg_.soft_max_deg);
    if (mode_changed) {
        integral_   = 0.0f;
        d_filtered_ = 0.0f;
    } else {
        const float limit =
            (cfg_.mode == JointControllerMode::PositionTrim) ? cfg_.max_trim_deg : cfg_.max_velocity_rpm;
        integral_ = clampFloat(integral_, -limit, limit);
    }
    return true;
}

void JointController::reset() noexcept
{
    active_            = false;
    had_target_        = false;
    active_generation_ = 0U;
    last_ms_           = 0U;
    hold_deg_          = 0.0f;
    ref_deg_           = 0.0f;
    prev_fb_deg_       = 0.0f;
    d_filtered_        = 0.0f;
    integral_          = 0.0f;
}

void JointController::step(const JointControllerInput& in, JointControllerOutput& out) noexcept
{
    out      = JointControllerOutput{};
    out.mode = cfg_.mode;

    if (!initialized_ || !in.enabled) {
        reset();
        return;
    }

    /* 1. 无扰切换：首次使能或代次变更时，锁存当前安全物理位为初始参考 */
    if (!active_ || (in.generation != active_generation_)) {
        const float safe_fb = clampFloat(in.feedback_deg, cfg_.soft_min_deg, cfg_.soft_max_deg);
        hold_deg_           = safe_fb;
        ref_deg_            = safe_fb;
        prev_fb_deg_        = in.feedback_deg;
        d_filtered_         = 0.0f;
        integral_           = 0.0f;
        had_target_         = in.has_target;
        active_generation_  = in.generation;
        last_ms_            = in.now_ms;
        active_             = true;
    }

    /* 2. 确定性采样步长 dt（32 位时间戳回绕安全） */
    uint32_t dt_ms = plat::base::elapsedSince(in.now_ms, last_ms_);
    last_ms_       = in.now_ms;

    const bool skip_dyn = (dt_ms == 0U);
    if (dt_ms > cfg_.max_dt_ms) {
        dt_ms = cfg_.max_dt_ms;
    }
    const float dt_s = skip_dyn ? 0.0f : (static_cast<float>(dt_ms) * 0.001f);

    /* 3. 目标丢失边沿：锁存当前整形参考为原地保持点，防止倒车回初始使能位 */
    if (had_target_ && !in.has_target) {
        hold_deg_ = clampFloat(ref_deg_, cfg_.soft_min_deg, cfg_.soft_max_deg);
    }
    had_target_ = in.has_target;

    /* 4. 期望目标软限位与轨迹斜率平滑 */
    float raw_goal = in.has_target ? in.target_deg : hold_deg_;
    if (raw_goal < cfg_.soft_min_deg) {
        raw_goal              = cfg_.soft_min_deg;
        out.soft_limit_active = true;
    } else if (raw_goal > cfg_.soft_max_deg) {
        raw_goal              = cfg_.soft_max_deg;
        out.soft_limit_active = true;
    }

    if (cfg_.max_slew_deg_per_s > 0.0f) {
        if (dt_s > 0.0f) {
            const float max_step = cfg_.max_slew_deg_per_s * dt_s;
            const float diff     = raw_goal - ref_deg_;
            if (diff > max_step) {
                ref_deg_ += max_step;
            } else if (diff < -max_step) {
                ref_deg_ -= max_step;
            } else {
                ref_deg_ = raw_goal;
            }
        }
    } else {
        ref_deg_ = raw_goal;
    }
    out.shaped_ref_deg = ref_deg_;

    /* 5. 未标定或反馈无效：执行开环直通策略（清零积分/微分，不做闭环修正） */
    if (!in.feedback_valid || !in.is_calibrated) {
        integral_       = 0.0f;
        d_filtered_     = 0.0f;
        prev_fb_deg_    = in.feedback_deg;
        out.open_loop   = true;
        out.should_emit = true;
        if (cfg_.mode == JointControllerMode::PositionTrim) {
            out.target_pos_deg = ref_deg_;
        } else {
            out.target_vel_rpm = 0.0f;
        }
        return;
    }

    /* 6. 外环闭环 PID（微分先行 + 死区 + 过流积分冻结 + 条件抗饱和） */
    const float error = ref_deg_ - in.feedback_deg;
    out.error_deg     = error;

    if (!skip_dyn && (dt_s > 0.0f)) {
        const float d_meas = -(in.feedback_deg - prev_fb_deg_) / dt_s;
        d_filtered_ += cfg_.d_filter_alpha * (d_meas - d_filtered_);
    }
    prev_fb_deg_ = in.feedback_deg;

    const float eff_error = (std::fabs(error) <= cfg_.deadband_deg) ? 0.0f : error;
    const float p_term    = cfg_.kp * eff_error;
    const float d_term    = cfg_.kd * d_filtered_;

    const float limit =
        (cfg_.mode == JointControllerMode::PositionTrim) ? cfg_.max_trim_deg : cfg_.max_velocity_rpm;
    const float raw_unsat = p_term + integral_ + d_term;
    const bool  saturated = (raw_unsat > limit) || (raw_unsat < -limit);
    const bool  unwinding =
        ((raw_unsat > limit) && (eff_error < 0.0f)) || ((raw_unsat < -limit) && (eff_error > 0.0f));
    const bool over_cur = (cfg_.current_limit_ma > 0.0f) && (std::fabs(in.current_ma) >= cfg_.current_limit_ma);

    out.current_limited = over_cur;

    if (!skip_dyn && (dt_s > 0.0f) && !over_cur && (!saturated || unwinding)) {
        integral_ += cfg_.ki * eff_error * dt_s;
        integral_ = clampFloat(integral_, -limit, limit);
    }

    const float pid_out = clampFloat(p_term + integral_ + d_term, -limit, limit);

    out.p_term      = p_term;
    out.i_term      = integral_;
    out.d_term      = d_term;
    out.open_loop   = false;
    out.should_emit = true;

    if (cfg_.mode == JointControllerMode::PositionTrim) {
        out.target_pos_deg = clampFloat(ref_deg_ + pid_out, cfg_.soft_min_deg, cfg_.soft_max_deg);
    } else {
        out.target_vel_rpm = pid_out;
    }
}

} // namespace sdk::motion
