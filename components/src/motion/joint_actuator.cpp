/*!
    \file       joint_actuator.cpp
    \brief      单轴关节执行器编排实现
*/

#include "sdk/motion/joint_actuator.hpp"
#include "plat/base/time_wrap.hpp"

namespace sdk::motion {

namespace {

constexpr uint32_t kDefaultSubmitDeadlineMs = 20U;

bool isDriverActive(sdk::motor::ControlState cs) noexcept
{
    return (cs == sdk::motor::ControlState::Enabled) || (cs == sdk::motor::ControlState::Running);
}

bool isDriverBlocked(sdk::motor::ControlState cs) noexcept
{
    return (cs == sdk::motor::ControlState::Stop) || (cs == sdk::motor::ControlState::Fault);
}

uint32_t makeSubmitDeadline(uint32_t now_ms) noexcept
{
    const uint32_t deadline = now_ms + kDefaultSubmitDeadlineMs;
    return (deadline == 0U) ? 1U : deadline;
}

} // namespace

JointActuator::JointActuator(sdk::motor::IMotorDriver& driver, const JointConfig& cfg) noexcept
    : JointActuator(driver, cfg, JointControllerConfig{})
{
}

JointActuator::JointActuator(sdk::motor::IMotorDriver&    driver,
                             const JointConfig&           cfg,
                             const JointControllerConfig& ctrl_cfg) noexcept
    : driver_(driver), joint_(cfg), requested_max_vel_rpm_(ctrl_cfg.max_velocity_rpm)
{
    JointControllerConfig cc = ctrl_cfg;
    applyJointLimitsToControllerConfig(cc);
    if (!controller_.init(cc)) {
        JointControllerConfig fallback{};
        requested_max_vel_rpm_ = fallback.max_velocity_rpm;
        applyJointLimitsToControllerConfig(fallback);
        (void)controller_.init(fallback);
    }
}

void JointActuator::applyJointLimitsToControllerConfig(JointControllerConfig& cc) const noexcept
{
    const JointConfig& jc   = joint_.config();
    cc.soft_min_deg         = uradToDeg(jc.soft_min_urad);
    cc.soft_max_deg         = uradToDeg(jc.soft_max_urad);
    const float max_vel_rpm = uradsToRpm(jc.max_velocity_urad_s);
    if (cc.max_velocity_rpm > max_vel_rpm) {
        cc.max_velocity_rpm = max_vel_rpm;
    }
}

void JointActuator::syncControllerLimits() noexcept
{
    JointControllerConfig cc = controller_.config();
    cc.max_velocity_rpm      = requested_max_vel_rpm_;
    applyJointLimitsToControllerConfig(cc);
    (void)controller_.updateConfig(cc);
}

bool JointActuator::calibrateZero() noexcept
{
    if (!joint_.calibrateZeroAtCurrentPosition()) {
        return false;
    }
    /* 标零后坐标系零点变更：清除旧目标并递增代次，触发无扰原地锁存 */
    has_target_    = false;
    last_ctrl_out_ = JointControllerOutput{};
    ++generation_;
    return true;
}

bool JointActuator::setConfig(const JointConfig& cfg) noexcept
{
    const bool prev_calibrated = joint_.isCalibrated();
    if (!joint_.setConfig(cfg)) {
        return false;
    }
    syncControllerLimits();
    if (prev_calibrated && !joint_.isCalibrated()) {
        has_target_    = false;
        last_ctrl_out_ = JointControllerOutput{};
        ++generation_;
    }
    return true;
}

bool JointActuator::setDirection(int8_t dir) noexcept
{
    const int8_t prev_dir = joint_.direction();
    if (!joint_.setDirection(dir)) {
        return false;
    }
    if (dir != prev_dir) {
        has_target_    = false;
        last_ctrl_out_ = JointControllerOutput{};
        ++generation_;
    }
    return true;
}

bool JointActuator::setControllerConfig(const JointControllerConfig& cfg) noexcept
{
    JointControllerConfig cc = cfg;
    applyJointLimitsToControllerConfig(cc);
    if (!controller_.updateConfig(cc)) {
        return false;
    }
    requested_max_vel_rpm_ = cfg.max_velocity_rpm;
    return true;
}

sdk::motor::SendResult JointActuator::target(const JointCommand& cmd, uint16_t seq, uint32_t now_ms) noexcept
{
    const sdk::motor::ControlState cs = driver_.controlState();
    if (isDriverBlocked(cs)) {
        return sdk::motor::SendResult::Blocked;
    }
    if (!isDriverActive(cs)) {
        return sdk::motor::SendResult::NotReady;
    }

    if ((cmd.deadline_ms != 0U) && plat::base::isTimeDue(now_ms, cmd.deadline_ms)) {
        return sdk::motor::SendResult::Expired;
    }

    /* 16 位序号半窗去重：相同或更旧序号一律丢弃 */
    if (has_seq_ && !plat::base::isSeqNewer16(seq, last_seq_)) {
        return sdk::motor::SendResult::Dropped;
    }

    switch (cmd.mode) {
    case JointMode::Position:
        break;
    case JointMode::Velocity: {
        const int32_t limit = joint_.config().max_velocity_urad_s;
        if ((cmd.velocity_urad_s > limit) || (cmd.velocity_urad_s < -limit)) {
            return sdk::motor::SendResult::ParamError;
        }
        break;
    }
    case JointMode::Torque: {
        if (!joint_.supportsTorque()) {
            return sdk::motor::SendResult::ParamError;
        }
        const int32_t limit = joint_.config().max_torque_unm;
        if ((cmd.torque_unm > limit) || (cmd.torque_unm < -limit)) {
            return sdk::motor::SendResult::ParamError;
        }
        break;
    }
    default:
        return sdk::motor::SendResult::ParamError;
    }

    active_cmd_ = cmd;
    last_seq_   = seq;
    has_seq_    = true;
    has_target_ = true;
    return sdk::motor::SendResult::Queued;
}

void JointActuator::tick(uint32_t now_ms) noexcept
{
    tick(now_ms, sdk::encoder::EncoderReading{});
}

void JointActuator::tick(uint32_t now_ms, const sdk::encoder::EncoderReading& enc) noexcept
{
    /* 1. 融合：encoder (可选) + motor -> JointState */
    sdk::motor::MotorState ms{};
    (void)driver_.readState(ms);
    const JointState js = joint_.update(now_ms, enc, ms);

    /* 2. 活跃态边沿跟踪：非活跃态复位；进入活跃态递增代次触发无扰切换 */
    const bool active = isDriverActive(driver_.controlState());
    if (!active) {
        controller_.reset();
        has_target_              = false;
        has_seq_                 = false;
        was_active_              = false;
        last_used_position_loop_ = false;
        last_ctrl_out_           = JointControllerOutput{};
        return;
    }

    if (!was_active_) {
        ++generation_;
        was_active_ = true;
    }

    /* 3. 判断当前目标是否新鲜 */
    const bool target_fresh = has_target_ && isTargetFresh(now_ms);
    if (has_target_ && !target_fresh) {
        has_target_ = false;
    }

    /* 4. 速度/力矩指令直通；位置指令与无目标/超时保持统一走外环控制器 */
    sdk::motor::Command mc{};
    if (target_fresh && (active_cmd_.mode != JointMode::Position)) {
        last_used_position_loop_ = false;
        last_ctrl_out_           = JointControllerOutput{};

        JointCommand jc = active_cmd_;
        jc.deadline_ms  = makeSubmitDeadline(now_ms);
        if (!joint_.toMotorCommand(jc, mc)) {
            return;
        }
        (void)driver_.submit(mc);
        return;
    }

    /* 从速度/力矩模式切回位置控制或保持时递增代次，无扰锁存当前物理位 */
    if (!last_used_position_loop_) {
        ++generation_;
        last_used_position_loop_ = true;
    }

    JointControllerInput in{};
    in.target_deg     = target_fresh ? uradToDeg(active_cmd_.position_urad) : 0.0f;
    in.feedback_deg   = uradToDeg(js.angle_urad);
    in.current_ma     = static_cast<float>(ms.current_ma);
    in.now_ms         = now_ms;
    in.generation     = generation_;
    in.enabled        = true;
    in.has_target     = target_fresh;
    in.feedback_valid = js.encoder_valid;
    in.is_calibrated  = js.calibrated;

    controller_.step(in, last_ctrl_out_);
    if (!last_ctrl_out_.should_emit) {
        return;
    }

    JointCommand jc{};
    if (last_ctrl_out_.mode == JointControllerMode::PositionTrim) {
        jc.mode          = JointMode::Position;
        jc.position_urad = degToUrad(last_ctrl_out_.target_pos_deg);
    } else {
        jc.mode            = JointMode::Velocity;
        jc.velocity_urad_s = rpmToUrads(last_ctrl_out_.target_vel_rpm);
    }
    jc.deadline_ms = makeSubmitDeadline(now_ms);

    if (!joint_.toMotorCommand(jc, mc)) {
        return;
    }
    (void)driver_.submit(mc);
}

bool JointActuator::isTargetFresh(uint32_t now_ms) const noexcept
{
    if (active_cmd_.deadline_ms == 0U) {
        return true;
    }
    return !plat::base::isTimeDue(now_ms, active_cmd_.deadline_ms);
}

} // namespace sdk::motion
