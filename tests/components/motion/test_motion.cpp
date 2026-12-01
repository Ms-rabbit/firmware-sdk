/*!
    \file       test_motion.cpp
    \brief      sdk::motion 全量单元测试（Joint / JointController / JointActuator + 双模式 + Bug 回归）
*/

#include "sdk/motion/joint.hpp"
#include "sdk/motion/joint_actuator.hpp"
#include "sdk/motion/joint_controller.hpp"
#include "sdk/motion/joint_types.hpp"
#include <cmath>
#include <gtest/gtest.h>
#include <limits>
#include <vector>

namespace {

using namespace sdk::motion;
using sdk::encoder::EncoderReading;
using sdk::motor::Command;
using sdk::motor::ControlMode;
using sdk::motor::ControlState;
using sdk::motor::IMotorDriver;
using sdk::motor::InitResult;
using sdk::motor::MotorState;
using sdk::motor::SendResult;

class FakeMotorDriver final : public IMotorDriver {
public:
    InitResult init() noexcept override { return InitResult::Success; }
    void       poll(uint32_t) noexcept override {}

    SendResult submit(const Command& cmd) noexcept override
    {
        submitted.push_back(cmd);
        last_cmd = cmd;
        ++submit_count;
        return submit_result;
    }

    SendResult enable() noexcept override
    {
        ++enable_calls;
        control_state = ControlState::Enabled;
        return SendResult::Queued;
    }

    SendResult disable() noexcept override
    {
        ++disable_calls;
        control_state = ControlState::Standby;
        return SendResult::Queued;
    }

    SendResult stop() noexcept override
    {
        ++stop_calls;
        control_state = ControlState::Stop;
        return SendResult::Queued;
    }

    SendResult clearFault() noexcept override
    {
        ++clear_fault_calls;
        control_state = ControlState::Standby;
        return SendResult::Queued;
    }

    bool readState(MotorState& out) const noexcept override
    {
        out = motor_state;
        return state_valid;
    }

    ControlState controlState() const noexcept override { return control_state; }
    bool         isOnline() const noexcept override { return motor_state.online; }

    MotorState           motor_state{};
    bool                 state_valid{true};
    ControlState         control_state{ControlState::Standby};
    SendResult           submit_result{SendResult::Queued};
    Command              last_cmd{};
    std::vector<Command> submitted{};
    uint32_t             submit_count{0U};
    uint32_t             enable_calls{0U};
    uint32_t             disable_calls{0U};
    uint32_t             stop_calls{0U};
    uint32_t             clear_fault_calls{0U};
};

EncoderReading makeEnc(int32_t pos_urad, int32_t vel_urad_s, uint32_t ts_ms, bool valid = true)
{
    EncoderReading r{};
    r.position_urad   = pos_urad;
    r.velocity_urad_s = vel_urad_s;
    r.timestamp_ms    = ts_ms;
    r.valid           = valid;
    return r;
}

MotorState makeMotor(int32_t angle_urad, int32_t vel_urad_s = 0, int32_t current_ma = 0, bool online = true)
{
    MotorState m{};
    m.angle_urad      = angle_urad;
    m.velocity_urad_s = vel_urad_s;
    m.current_ma      = current_ma;
    m.online          = online;
    return m;
}

/* =========================================================================
 * 1. 单位换算与配置校验
 * ========================================================================= */
TEST(MotionUnitTest, UnitConversionsRoundTrip)
{
    EXPECT_EQ(degToUrad(0.0f), 0);
    EXPECT_NEAR(uradToDeg(degToUrad(90.0f)), 90.0f, 1e-4f);
    EXPECT_NEAR(uradToDeg(degToUrad(-45.5f)), -45.5f, 1e-4f);
    EXPECT_NEAR(uradsToRpm(rpmToUrads(15.0f)), 15.0f, 1e-4f);
    EXPECT_NEAR(uradsToRpm(rpmToUrads(-12.5f)), -12.5f, 1e-4f);
}

TEST(MotionJointTest, RejectsInvalidConfig)
{
    JointConfig valid{};
    Joint       joint{valid};

    JointConfig bad = valid;
    bad.direction   = 0;
    EXPECT_FALSE(joint.setConfig(bad));

    bad            = valid;
    bad.gear_ratio = 0.0f;
    EXPECT_FALSE(joint.setConfig(bad));

    bad            = valid;
    bad.gear_ratio = std::numeric_limits<float>::infinity();
    EXPECT_FALSE(joint.setConfig(bad));

    bad                         = valid;
    bad.encoder_full_scale_urad = -1;
    EXPECT_FALSE(joint.setConfig(bad));

    bad               = valid;
    bad.soft_min_urad = 100;
    bad.soft_max_urad = 100;
    EXPECT_FALSE(joint.setConfig(bad));

    bad                     = valid;
    bad.max_velocity_urad_s = 0;
    EXPECT_FALSE(joint.setConfig(bad));

    bad                = valid;
    bad.max_torque_unm = 0;
    EXPECT_FALSE(joint.setConfig(bad));

    bad                            = valid;
    bad.torque_constant_unm_per_ma = -0.1f;
    EXPECT_FALSE(joint.setConfig(bad));

    /* 多圈线性编码器 full_scale == 0 是合法的 */
    JointConfig multi_turn             = valid;
    multi_turn.encoder_full_scale_urad = 0;
    EXPECT_TRUE(joint.setConfig(multi_turn));
}

/* =========================================================================
 * 2. Bug 1 回归：正负极性 + 非零电机上电偏置，上下行严格互逆 & 掉线降级无跳变
 * ========================================================================= */
TEST(MotionJointTest, UpDownKinematicsStrictlyInverseWithNonZeroMotorOffset)
{
    for (int8_t dir : {int8_t{1}, int8_t{-1}}) {
        JointConfig cfg{};
        cfg.direction               = dir;
        cfg.gear_ratio              = 50.0f;
        cfg.encoder_full_scale_urad = 6283185;
        cfg.encoder_timeout_ms      = 50U;
        cfg.soft_min_urad           = -1500000;
        cfg.soft_max_urad           = 1500000;

        Joint joint{cfg};

        const int32_t enc_zero   = 1200000;
        const int32_t motor_zero = 5000000; /* 电机上电任意多圈位置 */

        /* 初始融合，尚未标零 */
        JointState st = joint.update(100U, makeEnc(enc_zero, 0, 100U), makeMotor(motor_zero));
        EXPECT_TRUE(st.encoder_valid);
        EXPECT_FALSE(st.calibrated);
        EXPECT_EQ(st.fault, JointFault::NotCalibrated);
        EXPECT_EQ(st.angle_urad, 0);

        /* 标零瞬间同步刷新 motor-joint offset 与 state */
        ASSERT_TRUE(joint.calibrateZeroAtCurrentPosition());
        EXPECT_TRUE(joint.isCalibrated());
        EXPECT_EQ(joint.zeroOffsetUrad(), enc_zero);
        EXPECT_EQ(joint.motorJointOffsetUrad(), motor_zero);
        EXPECT_EQ(joint.state().angle_urad, 0);
        EXPECT_EQ(joint.state().fault, JointFault::None);

        /* 下行关节目标 +200000 urad -> 电机绝对目标 */
        JointCommand jc{};
        jc.mode          = JointMode::Position;
        jc.position_urad = 200000;
        jc.deadline_ms   = 150U;

        Command mc{};
        ASSERT_TRUE(joint.toMotorCommand(jc, mc));
        EXPECT_EQ(mc.mode, ControlMode::Position);
        const int32_t expected_motor = motor_zero + static_cast<int32_t>(200000 * dir * 50);
        EXPECT_EQ(mc.position_urad, expected_motor);

        /* 模拟外部编码器超时离线，但电机精确到达 expected_motor -> 降级反算应精确互逆 */
        st = joint.update(200U, makeEnc(enc_zero, 0, 100U), makeMotor(expected_motor, 100000));
        EXPECT_FALSE(st.encoder_valid);
        EXPECT_TRUE(st.calibrated);
        EXPECT_EQ(st.fault, JointFault::SensorTimeout);
        EXPECT_NEAR(st.angle_urad, 200000, 1);
        EXPECT_NEAR(st.velocity_urad_s, 2000 * dir, 1);
    }
}

/* =========================================================================
 * 3. 单圈绝对编码器跨 0 / 2pi 回绕 & 多圈线性无回绕
 * ========================================================================= */
TEST(MotionJointTest, SingleTurnEncoderShortestAngleWraparound)
{
    JointConfig cfg{};
    cfg.direction               = 1;
    cfg.gear_ratio              = 10.0f;
    cfg.encoder_full_scale_urad = 6283185; /* 2*pi */

    Joint joint{cfg};

    /* 零位设在 100000 urad，关节向负方向跨零到 6183185 urad -> 应为 -200000 urad */
    (void)joint.update(10U, makeEnc(100000, 0, 10U), makeMotor(0));
    ASSERT_TRUE(joint.calibrateZeroAtCurrentPosition());

    JointState st = joint.update(20U, makeEnc(6183185, 0, 20U), makeMotor(-2000000));
    EXPECT_EQ(st.angle_urad, -200000);
    EXPECT_EQ(st.fault, JointFault::None);

    /* 反向跨零：零位设在 6183185 urad，关节向正方向跨零到 100000 urad -> +200000 urad */
    joint.reset();
    (void)joint.update(30U, makeEnc(6183185, 0, 30U), makeMotor(0));
    ASSERT_TRUE(joint.calibrateZeroAtCurrentPosition());

    st = joint.update(40U, makeEnc(100000, 0, 40U), makeMotor(2000000));
    EXPECT_EQ(st.angle_urad, 200000);

    /* full_scale == 0 多圈线性编码器不做回绕 */
    cfg.encoder_full_scale_urad = 0;
    cfg.soft_min_urad           = -10000000;
    cfg.soft_max_urad           = 10000000;
    Joint linear{cfg};
    (void)linear.update(10U, makeEnc(100000, 0, 10U), makeMotor(0));
    ASSERT_TRUE(linear.calibrateZeroAtCurrentPosition());
    st = linear.update(20U, makeEnc(6183185, 0, 20U), makeMotor(0));
    EXPECT_EQ(st.angle_urad, 6083185);
}

/* =========================================================================
 * 4. Bug 2 回归：力矩上下行极性一致 + 速度/力矩安全裁剪
 * ========================================================================= */
TEST(MotionJointTest, TorquePolarityConsistentAndClamped)
{
    JointConfig cfg{};
    cfg.direction                  = -1;
    cfg.gear_ratio                 = 50.0f;
    cfg.max_velocity_urad_s        = 300000;
    cfg.max_torque_unm             = 50000;
    cfg.torque_constant_unm_per_ma = 10.0f; /* Kt * gear = 500 uNm/mA */

    Joint joint{cfg};
    EXPECT_TRUE(joint.supportsTorque());

    /* 下行正力矩 +25000 uNm (dir = -1) -> 电机 -50 mA */
    JointCommand jc{};
    jc.mode       = JointMode::Torque;
    jc.torque_unm = 25000;
    Command mc{};
    ASSERT_TRUE(joint.toMotorCommand(jc, mc));
    EXPECT_EQ(mc.mode, ControlMode::Current);
    EXPECT_EQ(mc.current_ma, -50);

    /* 上行电机 -50 mA -> 关节正力矩 +25000 uNm（符号严格一致） */
    JointState st = joint.update(10U, makeEnc(0, 0, 10U), makeMotor(0, 0, -50));
    EXPECT_EQ(st.torque_unm, 25000);

    /* 超 max_torque_unm 裁剪至 50000 uNm -> -100 mA */
    jc.torque_unm = 999999;
    ASSERT_TRUE(joint.toMotorCommand(jc, mc));
    EXPECT_EQ(mc.current_ma, -100);

    /* 超 max_velocity_urad_s 裁剪至 300000 urad/s -> -15000000 urad/s */
    jc.mode            = JointMode::Velocity;
    jc.velocity_urad_s = 999999;
    ASSERT_TRUE(joint.toMotorCommand(jc, mc));
    EXPECT_EQ(mc.mode, ControlMode::Velocity);
    EXPECT_EQ(mc.velocity_urad_s, -15000000);

    /* Kt == 0 禁止力矩模式 */
    cfg.torque_constant_unm_per_ma = 0.0f;
    ASSERT_TRUE(joint.setConfig(cfg));
    EXPECT_FALSE(joint.supportsTorque());
    jc.mode = JointMode::Torque;
    EXPECT_FALSE(joint.toMotorCommand(jc, mc));
}

/* =========================================================================
 * 5. 新需求：未标定相对开环位置控制 + 纯电机轴（无外部编码器）
 * ========================================================================= */
TEST(MotionJointTest, UncalibratedOpenLoopAndPureMotorAxis)
{
    JointConfig cfg{};
    cfg.direction            = -1;
    cfg.use_external_encoder = false;
    cfg.gear_ratio           = 20.0f;
    cfg.soft_min_urad        = -1000000;
    cfg.soft_max_urad        = 1000000;

    Joint joint{cfg};

    /* 电机刚启动未上线：无法标零，故障为 SensorTimeout */
    JointState st = joint.update(10U, EncoderReading{}, makeMotor(0, 0, 0, /*online=*/false));
    EXPECT_FALSE(st.encoder_valid);
    EXPECT_FALSE(st.calibrated);
    EXPECT_EQ(st.fault, JointFault::SensorTimeout);
    EXPECT_FALSE(joint.calibrateZeroAtCurrentPosition());

    /* 电机上线，上电位置 4000000 urad -> 自动锁存开环临时零点，angle_urad = 0 */
    st = joint.update(20U, EncoderReading{}, makeMotor(4000000, 0, 0, /*online=*/true));
    EXPECT_TRUE(st.encoder_valid);
    EXPECT_FALSE(st.calibrated);
    EXPECT_EQ(st.fault, JointFault::NotCalibrated);
    EXPECT_EQ(st.angle_urad, 0);

    /* 未标定时即可安全下发开环位置目标 +50000 urad（相对当前位置） */
    JointCommand jc{};
    jc.mode          = JointMode::Position;
    jc.position_urad = 50000;
    Command mc{};
    ASSERT_TRUE(joint.toMotorCommand(jc, mc));
    EXPECT_EQ(mc.position_urad, 4000000 + 50000 * (-1) * 20); /* 3000000 */

    /* 电机执行到达 3000000 -> 未标定状态依然连续反馈 +50000 urad */
    st = joint.update(30U, EncoderReading{}, makeMotor(3000000, 0, 0, /*online=*/true));
    EXPECT_EQ(st.angle_urad, 50000);
    EXPECT_EQ(st.fault, JointFault::NotCalibrated);

    /* 在此处标零 -> 3000000 成为新零点，angle_urad 立刻归零，故障清为 None */
    ASSERT_TRUE(joint.calibrateZeroAtCurrentPosition());
    EXPECT_TRUE(joint.isCalibrated());
    EXPECT_EQ(joint.state().angle_urad, 0);
    EXPECT_EQ(joint.state().fault, JointFault::None);

    /* 超软限位上报 SoftLimitReached */
    st = joint.update(40U, EncoderReading{}, makeMotor(3000000 - 1100000 * 20, 0, 0, true));
    EXPECT_EQ(st.angle_urad, 1100000);
    EXPECT_EQ(st.fault, JointFault::SoftLimitReached);
}

/* =========================================================================
 * 6. JointController：开环策略、无扰切入、目标丢失不倒车、PID 抗饱和与过流冻结
 * ========================================================================= */
TEST(MotionControllerTest, OpenLoopWhenUncalibratedAndNoDerivativeSpikeOnCalibrate)
{
    JointController       ctrl{};
    JointControllerConfig cfg{};
    cfg.mode              = JointControllerMode::PositionTrim;
    cfg.kp                = 0.5f;
    cfg.ki                = 2.0f;
    cfg.kd                = 0.05f;
    cfg.max_slew_deg_per_s = 100.0f;
    ASSERT_TRUE(ctrl.init(cfg));

    JointControllerInput  in{};
    JointControllerOutput out{};
    in.enabled        = true;
    in.generation     = 1U;
    in.has_target     = true;
    in.target_deg     = 20.0f;
    in.feedback_deg   = 0.0f;
    in.feedback_valid = true;
    in.is_calibrated  = false; /* 未标定：必须走开环直通 */
    in.now_ms         = 1000U;

    ctrl.step(in, out);
    EXPECT_TRUE(out.should_emit);
    EXPECT_TRUE(out.open_loop);
    EXPECT_FLOAT_EQ(out.target_pos_deg, 0.0f);
    EXPECT_FLOAT_EQ(out.i_term, 0.0f);

    /* 100ms 后斜坡应走 10 deg，纯开环不做 PID 修正 */
    in.now_ms       = 1010U;
    in.feedback_deg = 5.0f;
    ctrl.step(in, out);
    EXPECT_TRUE(out.open_loop);
    EXPECT_NEAR(out.shaped_ref_deg, 1.0f, 1e-4f);
    EXPECT_NEAR(out.target_pos_deg, 1.0f, 1e-4f);
    EXPECT_FLOAT_EQ(out.p_term, 0.0f);
    EXPECT_FLOAT_EQ(out.i_term, 0.0f);
    EXPECT_FLOAT_EQ(out.d_term, 0.0f);

    /* 标定恢复第一拍：prev_fb_deg_ 已被同步为 5.0f，若当前反馈仍为 5.0f，不应有微分尖峰 */
    in.now_ms        = 1020U;
    in.is_calibrated = true;
    in.feedback_deg  = 5.0f;
    ctrl.step(in, out);
    EXPECT_FALSE(out.open_loop);
    EXPECT_FLOAT_EQ(out.d_term, 0.0f);

    /* VelocityCascade 未标定时安全输出 0 rpm */
    cfg.mode = JointControllerMode::VelocityCascade;
    ASSERT_TRUE(ctrl.updateConfig(cfg));
    in.now_ms        = 1030U;
    in.is_calibrated = false;
    ctrl.step(in, out);
    EXPECT_TRUE(out.open_loop);
    EXPECT_TRUE(out.should_emit);
    EXPECT_FLOAT_EQ(out.target_vel_rpm, 0.0f);
}

TEST(MotionControllerTest, TargetLossHoldsCurrentRefWithoutRewinding)
{
    JointController       ctrl{};
    JointControllerConfig cfg{};
    cfg.mode               = JointControllerMode::PositionTrim;
    cfg.kp                 = 0.0f;
    cfg.ki                 = 0.0f;
    cfg.kd                 = 0.0f;
    cfg.max_slew_deg_per_s = 1000.0f; /* 1 deg/ms */
    ASSERT_TRUE(ctrl.init(cfg));

    JointControllerInput  in{};
    JointControllerOutput out{};
    in.enabled        = true;
    in.generation     = 1U;
    in.feedback_valid = true;
    in.is_calibrated  = true;

    /* 使能锁存初始位 0 deg，随后给目标 50 deg */
    in.now_ms       = 0U;
    in.feedback_deg = 0.0f;
    in.has_target   = true;
    in.target_deg   = 50.0f;
    ctrl.step(in, out);

    for (uint32_t t = 1U; t <= 50U; ++t) {
        in.now_ms       = t;
        in.feedback_deg = static_cast<float>(t);
        ctrl.step(in, out);
    }
    EXPECT_NEAR(out.shaped_ref_deg, 50.0f, 1e-4f);

    /* 目标丢失 (has_target: true -> false)：必须锁存 50 deg，不得倒车回 0 deg */
    in.has_target = false;
    in.target_deg = 0.0f;
    for (uint32_t t = 51U; t <= 70U; ++t) {
        in.now_ms = t;
        ctrl.step(in, out);
    }
    EXPECT_NEAR(ctrl.holdDeg(), 50.0f, 1e-4f);
    EXPECT_NEAR(out.shaped_ref_deg, 50.0f, 1e-4f);
    EXPECT_NEAR(out.target_pos_deg, 50.0f, 1e-4f);
}

TEST(MotionControllerTest, PidAntiWindupCurrentFreezeAndTimeWrap)
{
    JointController       ctrl{};
    JointControllerConfig cfg{};
    cfg.mode               = JointControllerMode::PositionTrim;
    cfg.kp                 = 1.0f;
    cfg.ki                 = 10.0f;
    cfg.kd                 = 0.0f;
    cfg.max_slew_deg_per_s = 0.0f; /* 不限斜率，便于验证 PID */
    cfg.deadband_deg       = 0.1f;
    cfg.max_trim_deg       = 5.0f;
    cfg.current_limit_ma   = 150.0f;
    ASSERT_TRUE(ctrl.init(cfg));

    JointControllerInput  in{};
    JointControllerOutput out{};
    in.enabled        = true;
    in.generation     = 1U;
    in.has_target     = true;
    in.feedback_valid = true;
    in.is_calibrated  = true;

    /* 跨 UINT32_MAX 回绕时间戳测试 */
    in.now_ms       = 0xFFFFFFFCU;
    in.feedback_deg = 0.0f;
    in.target_deg   = 0.05f; /* 死区内 */
    ctrl.step(in, out);

    in.now_ms = 0xFFFFFFFEU; /* dt = 2ms */
    ctrl.step(in, out);
    EXPECT_FLOAT_EQ(out.p_term, 0.0f);
    EXPECT_FLOAT_EQ(out.i_term, 0.0f);

    /* 正常误差 +1 deg，dt = 10ms 跨 0 回绕 */
    in.now_ms     = 0x00000008U;
    in.target_deg = 1.0f;
    ctrl.step(in, out);
    EXPECT_NEAR(out.p_term, 1.0f, 1e-4f);
    EXPECT_NEAR(out.i_term, 0.1f, 1e-4f);

    /* 过流冻结积分 */
    const float frozen_i = out.i_term;
    in.now_ms            = 0x00000012U;
    in.current_ma        = -200.0f;
    ctrl.step(in, out);
    EXPECT_TRUE(out.current_limited);
    EXPECT_FLOAT_EQ(out.i_term, frozen_i);

    /* 饱和抗 windup：大正向误差使 p_term > max_trim_deg，积分不再增加 */
    in.current_ma = 0.0f;
    in.target_deg = 20.0f;
    in.now_ms     = 0x0000001CU;
    ctrl.step(in, out);
    EXPECT_FLOAT_EQ(out.i_term, frozen_i);
    EXPECT_NEAR(out.target_pos_deg, 25.0f, 1e-4f);
}

/* =========================================================================
 * 7. JointActuator：序号回绕、超时稳态保持（不漂移）、模式切换与标零无扰、限位单一真值源
 * ========================================================================= */
TEST(MotionActuatorTest, TargetGateLifecycleSeqWrapAndExpiration)
{
    FakeMotorDriver drv{};
    JointConfig     cfg{};
    cfg.max_velocity_urad_s        = 200000;
    cfg.max_torque_unm             = 10000;
    cfg.torque_constant_unm_per_ma = 5.0f;

    JointActuator actuator{drv, cfg};

    JointCommand cmd{};
    cmd.mode          = JointMode::Position;
    cmd.position_urad = 100000;
    cmd.deadline_ms   = 200U;

    /* Standby -> NotReady */
    EXPECT_EQ(actuator.target(cmd, 1U, 100U), SendResult::NotReady);

    /* Stop / Fault -> Blocked */
    drv.control_state = ControlState::Stop;
    EXPECT_EQ(actuator.target(cmd, 1U, 100U), SendResult::Blocked);
    drv.control_state = ControlState::Fault;
    EXPECT_EQ(actuator.target(cmd, 1U, 100U), SendResult::Blocked);

    /* Enabled -> 正常校验与 16 位序号回绕去重 */
    drv.control_state = ControlState::Enabled;
    EXPECT_EQ(actuator.target(cmd, 0xFFFEU, 100U), SendResult::Queued);
    EXPECT_EQ(actuator.target(cmd, 0xFFFEU, 101U), SendResult::Dropped);
    EXPECT_EQ(actuator.target(cmd, 0xFFFDU, 101U), SendResult::Dropped);
    EXPECT_EQ(actuator.target(cmd, 0x0001U, 102U), SendResult::Queued); /* 跨 0 回绕成功 */

    /* 已过期指令直接拒绝 */
    cmd.deadline_ms = 100U;
    EXPECT_EQ(actuator.target(cmd, 0x0002U, 100U), SendResult::Expired);

    /* 超速 / 超力矩拒绝 */
    JointCommand vcmd{};
    vcmd.mode            = JointMode::Velocity;
    vcmd.velocity_urad_s = 250000;
    EXPECT_EQ(actuator.target(vcmd, 0x0003U, 105U), SendResult::ParamError);

    JointCommand tcmd{};
    tcmd.mode       = JointMode::Torque;
    tcmd.torque_unm = -20000;
    EXPECT_EQ(actuator.target(tcmd, 0x0003U, 105U), SendResult::ParamError);
}

TEST(MotionActuatorTest, TimeoutHoldsViaControllerAndResistsExternalSag)
{
    FakeMotorDriver drv{};
    drv.motor_state   = makeMotor(0, 0, 0, true);
    drv.control_state = ControlState::Enabled;

    JointConfig cfg{};
    cfg.direction   = 1;
    cfg.gear_ratio  = 10.0f;
    cfg.soft_min_urad = degToUrad(-90.0f);
    cfg.soft_max_urad = degToUrad(90.0f);

    JointControllerConfig cc{};
    cc.mode               = JointControllerMode::PositionTrim;
    cc.kp                 = 0.5f;
    cc.ki                 = 2.0f;
    cc.kd                 = 0.0f;
    cc.max_slew_deg_per_s = 0.0f;
    cc.deadband_deg       = 0.0f;

    JointActuator actuator{drv, cfg, cc};

    /* 标零于 0 */
    actuator.tick(0U, makeEnc(0, 0, 0U));
    ASSERT_TRUE(actuator.calibrateZero());

    /* 下发目标 30 deg，有效期至 t = 50ms */
    JointCommand cmd{};
    cmd.mode          = JointMode::Position;
    cmd.position_urad = degToUrad(30.0f);
    cmd.deadline_ms   = 50U;
    ASSERT_EQ(actuator.target(cmd, 1U, 10U), SendResult::Queued);

    /* 到达 30 deg */
    const int32_t pos30 = degToUrad(30.0f);
    drv.motor_state     = makeMotor(pos30 * 10);
    actuator.tick(10U, makeEnc(pos30, 0, 10U));
    actuator.tick(20U, makeEnc(pos30, 0, 20U));
    EXPECT_NEAR(actuator.lastControllerOutput().shaped_ref_deg, 30.0f, 1e-2f);

    /* t = 60ms 目标过期，模拟外力把关节压沉到 28 deg：
       控制器应保持 hold = 30 deg 并输出 > 30 deg 的微调指令抗下沉，绝不随波逐流重锁 28 deg */
    const int32_t pos28 = degToUrad(28.0f);
    drv.motor_state     = makeMotor(pos28 * 10);
    actuator.tick(60U, makeEnc(pos28, 0, 60U));
    EXPECT_NEAR(actuator.lastControllerOutput().shaped_ref_deg, 30.0f, 1e-2f);
    EXPECT_GT(actuator.lastControllerOutput().target_pos_deg, 30.5f);
    EXPECT_GT(drv.last_cmd.position_urad, pos30 * 10);
}

TEST(MotionActuatorTest, CalibrateZeroAndModeSwitchAreBumpless)
{
    FakeMotorDriver drv{};
    drv.motor_state   = makeMotor(1000000, 0, 0, true);
    drv.control_state = ControlState::Enabled;

    JointConfig cfg{};
    cfg.direction            = 1;
    cfg.use_external_encoder = false; /* 纯电机轴测试 */
    cfg.gear_ratio           = 10.0f;
    cfg.soft_min_urad        = degToUrad(-90.0f);
    cfg.soft_max_urad        = degToUrad(90.0f);

    JointControllerConfig cc{};
    cc.mode               = JointControllerMode::PositionTrim;
    cc.kp                 = 0.5f;
    cc.ki                 = 1.0f;
    cc.max_slew_deg_per_s = 0.0f;

    JointActuator actuator{drv, cfg, cc};

    /* 1. 未标定开环位置控制：走 +20 deg */
    actuator.tick(10U);
    EXPECT_TRUE(actuator.lastControllerOutput().open_loop);

    JointCommand cmd{};
    cmd.mode          = JointMode::Position;
    cmd.position_urad = degToUrad(20.0f);
    cmd.deadline_ms   = 1000U;
    ASSERT_EQ(actuator.target(cmd, 1U, 20U), SendResult::Queued);
    actuator.tick(20U);
    EXPECT_TRUE(actuator.lastControllerOutput().open_loop);
    const int32_t motor_at_20 = drv.last_cmd.position_urad;
    EXPECT_NEAR(motor_at_20, 1000000 + degToUrad(20.0f) * 10, 10);

    /* 2. 电机到达 +20 deg 后执行标零：下一拍必须稳停在 motor_at_20，不得跳变，且转入闭环 */
    drv.motor_state = makeMotor(motor_at_20, 0, 0, true);
    actuator.tick(30U);
    ASSERT_TRUE(actuator.calibrateZero());
    actuator.tick(40U);
    EXPECT_FALSE(actuator.lastControllerOutput().open_loop);
    EXPECT_NEAR(actuator.lastControllerOutput().shaped_ref_deg, 0.0f, 1e-3f);
    EXPECT_NEAR(drv.last_cmd.position_urad, motor_at_20, 10);

    /* 3. 切到速度模式移动，再切回位置模式应无扰锁存新位置 */
    JointCommand vcmd{};
    vcmd.mode            = JointMode::Velocity;
    vcmd.velocity_urad_s = 100000;
    vcmd.deadline_ms     = 60U;
    ASSERT_EQ(actuator.target(vcmd, 2U, 45U), SendResult::Queued);
    actuator.tick(50U);
    EXPECT_EQ(drv.last_cmd.mode, ControlMode::Velocity);

    /* 速度模式期间电机移动了 +15 deg，随后速度目标在 t = 70ms 过期切回位置保持 */
    const int32_t motor_moved = motor_at_20 + degToUrad(15.0f) * 10;
    drv.motor_state           = makeMotor(motor_moved, 0, 0, true);
    actuator.tick(70U);
    EXPECT_EQ(drv.last_cmd.mode, ControlMode::Position);
    EXPECT_NEAR(actuator.lastControllerOutput().shaped_ref_deg, 15.0f, 1e-2f);
    EXPECT_NEAR(drv.last_cmd.position_urad, motor_moved, 20);
}

TEST(MotionActuatorTest, ConfigSyncSingleSourceOfTruthAndMultiAxisIsolation)
{
    FakeMotorDriver drv0{};
    FakeMotorDriver drv1{};
    drv0.motor_state   = makeMotor(100000, 0, 0, true);
    drv1.motor_state   = makeMotor(-200000, 0, 0, true);
    drv0.control_state = ControlState::Enabled;
    drv1.control_state = ControlState::Enabled;

    JointConfig cfg0{};
    cfg0.direction            = 1;
    cfg0.use_external_encoder = true;
    cfg0.gear_ratio           = 10.0f;
    cfg0.soft_min_urad        = degToUrad(-30.0f);
    cfg0.soft_max_urad        = degToUrad(60.0f);
    cfg0.max_velocity_urad_s  = rpmToUrads(5.0f);

    JointConfig cfg1{};
    cfg1.direction            = -1;
    cfg1.use_external_encoder = false;
    cfg1.gear_ratio           = 20.0f;
    cfg1.soft_min_urad        = degToUrad(-45.0f);
    cfg1.soft_max_urad        = degToUrad(45.0f);
    cfg1.max_velocity_urad_s  = rpmToUrads(10.0f);

    JointControllerConfig cc{};
    cc.max_velocity_rpm = 20.0f;

    JointActuator axis0{drv0, cfg0, cc};
    JointActuator axis1{drv1, cfg1, cc};

    /* 构造时已自动将 JointConfig 软限位与速度上限同步给控制器 */
    EXPECT_NEAR(axis0.controller().config().soft_min_deg, -30.0f, 1e-3f);
    EXPECT_NEAR(axis0.controller().config().soft_max_deg, 60.0f, 1e-3f);
    EXPECT_NEAR(axis0.controller().config().max_velocity_rpm, 5.0f, 1e-3f);

    EXPECT_NEAR(axis1.controller().config().soft_min_deg, -45.0f, 1e-3f);
    EXPECT_NEAR(axis1.controller().config().soft_max_deg, 45.0f, 1e-3f);
    EXPECT_NEAR(axis1.controller().config().max_velocity_rpm, 10.0f, 1e-3f);

    /* 放宽 JointConfig 速度上限后，自动恢复至用户请求的 20 rpm 上限（或新物理上限 15 rpm） */
    cfg0.max_velocity_urad_s = rpmToUrads(15.0f);
    cfg0.soft_max_urad       = degToUrad(80.0f);
    ASSERT_TRUE(axis0.setConfig(cfg0));
    EXPECT_NEAR(axis0.controller().config().soft_max_deg, 80.0f, 1e-3f);
    EXPECT_NEAR(axis0.controller().config().max_velocity_rpm, 15.0f, 1e-3f);

    /* 两轴独立运行互不干扰 */
    axis0.tick(10U, makeEnc(500000, 0, 10U));
    axis1.tick(10U);
    ASSERT_TRUE(axis0.calibrateZero());
    ASSERT_TRUE(axis1.calibrateZero());

    JointCommand c0{};
    c0.mode          = JointMode::Position;
    c0.position_urad = degToUrad(10.0f);
    JointCommand c1{};
    c1.mode          = JointMode::Position;
    c1.position_urad = degToUrad(-10.0f);

    ASSERT_EQ(axis0.target(c0, 1U, 15U), SendResult::Queued);
    ASSERT_EQ(axis1.target(c1, 1U, 15U), SendResult::Queued);

    /* 标零后的首拍（generation 变更）先无扰锁存当前零位，随后下一拍按斜率平稳步进 */
    axis0.tick(20U, makeEnc(500000, 0, 20U));
    axis1.tick(20U);
    EXPECT_EQ(drv0.last_cmd.position_urad, 100000);
    EXPECT_EQ(drv1.last_cmd.position_urad, -200000);

    axis0.tick(30U, makeEnc(500000, 0, 30U));
    axis1.tick(30U);
    EXPECT_GT(drv0.last_cmd.position_urad, 100000);  /* +dir, +angle -> 正向增加 */
    EXPECT_GT(drv1.last_cmd.position_urad, -200000); /* -dir, -angle -> 正向增加 */
}

} // namespace
