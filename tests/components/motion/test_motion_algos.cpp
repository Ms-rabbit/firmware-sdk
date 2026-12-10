#include <cmath>
#include <cstdint>
#include <limits>

#include <gtest/gtest.h>

#include "sdk/motion/admittance_controller.h"
#include "sdk/motion/pid_controller.h"
#include "sdk/motion/quintic_scurve.h"

TEST(SdkMotionAlgosTest, PidAvoidsFirstFrameDerivativeKickWrapsMultiTurnAndRejectsNaN) {
    Sdk_PidController_t pid{};
    pid.kp = 2.0f;
    pid.ki = 0.0f;
    pid.kd = 5.0f;
    pid.tau = 0.02f;
    pid.lim_min = -100.0f;
    pid.lim_max = 100.0f;
    pid.lim_min_int = -20.0f;
    pid.lim_max_int = 20.0f;
    pid.sample_time_s = 0.001f;
    pid.wrap_period = 360.0f;

    ASSERT_EQ(Sdk_Pid_Init(&pid), STATUS_OK);

    /* 非零初值首帧不应产生微分尖峰（measurement == setpoint == 120° -> 输出严格为 0） */
    float out = 999.0f;
    ASSERT_EQ(Sdk_Pid_Update(&pid, 120.0f, 120.0f, &out), STATUS_OK);
    EXPECT_FLOAT_EQ(pid.differentiator, 0.0f);
    EXPECT_FLOAT_EQ(out, 0.0f);

    /* 超过 540° 的大角度差（725° vs 355° -> 差 370° -> 归一化 +10°） */
    ASSERT_EQ(Sdk_Pid_Update(&pid, 725.0f, 120.0f, &out), STATUS_OK);
    /* 725 - 120 = 605 -> 605 - 720 = -115° -> kp * (-115) = -230 -> 限幅 -100 */
    EXPECT_FLOAT_EQ(out, -100.0f);

    /* NaN 输入应立即清零输出并返回 STATUS_ERR_RANGE */
    const float qnan = std::numeric_limits<float>::quiet_NaN();
    EXPECT_EQ(Sdk_Pid_Update(&pid, qnan, 0.0f, &out), STATUS_ERR_RANGE);
    EXPECT_FLOAT_EQ(out, 0.0f);
    EXPECT_FLOAT_EQ(pid.out, 0.0f);
}

TEST(SdkMotionAlgosTest, QuinticScurveReachesTargetSmoothlyAndGuardsNaN) {
    Sdk_QuinticScurve_t sc{};
    ASSERT_EQ(Sdk_Scurve_Plan(&sc, 0.0f, 60.0f, 180.0f, 720.0f), STATUS_OK);
    EXPECT_TRUE(sc.is_planning);
    EXPECT_GT(sc.total_time_s, 0.01f);

    float prev_pos = sc.current_ref_pos;
    for (int i = 0; i < 2000 && sc.is_planning; ++i) {
        ASSERT_EQ(Sdk_Scurve_Step(&sc, 0.001f), STATUS_OK);
        EXPECT_GE(sc.current_ref_pos, prev_pos - 1e-4f);
        EXPECT_LE(sc.current_ref_vel, 180.5f);
        prev_pos = sc.current_ref_pos;
    }
    EXPECT_FALSE(sc.is_planning);
    EXPECT_NEAR(sc.current_ref_pos, 60.0f, 1e-3f);
    EXPECT_FLOAT_EQ(sc.current_ref_vel, 0.0f);

    const float qnan = std::numeric_limits<float>::quiet_NaN();
    EXPECT_EQ(Sdk_Scurve_Plan(&sc, qnan, 10.0f, 180.0f, 720.0f), STATUS_ERR_RANGE);
    EXPECT_EQ(Sdk_Scurve_Step(&sc, qnan), STATUS_ERR_RANGE);
}

TEST(SdkMotionAlgosTest, AdmittanceSupportsBidirectionalAndUnilateralWraparoundAndDecay) {
    Sdk_AdmittanceState_t st{};
    Sdk_AdmittanceParams_t params{};
    params.mass_m = 0.002f;
    params.damp_b = 0.05f;
    params.stiff_k = 0.0f;
    params.lpf_alpha = 0.50f;
    params.max_vel = 90.0f;
    params.min_offset = -15.0f;
    params.max_offset = 15.0f;
    params.dt_max_s = 0.030f;
    params.unilateral_positive_only = false;

    /* 1. 双向导纳：负向力差应向负方向顺应退让，且可衰减回零 */
    uint32_t tick = 0xFFFFFFF0U;
    ASSERT_EQ(Sdk_Admittance_Reset(&st, tick), STATUS_OK);

    float offset = 0.0f;
    for (int i = 0; i < 15; ++i) {
        tick += 10U;
        ASSERT_EQ(Sdk_Admittance_Step(&st, &params, -5.0f, 0.0f, tick, &offset), STATUS_OK);
    }
    EXPECT_LT(offset, -0.5f);
    EXPECT_GE(offset, params.min_offset);

    for (int i = 0; i < 200; ++i) {
        tick += 10U;
        ASSERT_EQ(Sdk_Admittance_DecayToZero(&st, 20.0f, 0.030f, tick, &offset), STATUS_OK);
    }
    EXPECT_FLOAT_EQ(offset, 0.0f);

    /* 2. 单向导纳模式 + NaN 冻结校验 */
    params.min_offset = 0.0f;
    params.unilateral_positive_only = true;
    for (int i = 0; i < 20; ++i) {
        tick += 10U;
        ASSERT_EQ(Sdk_Admittance_Step(&st, &params, 6.0f, 1.0f, tick, &offset), STATUS_OK);
    }
    EXPECT_GT(offset, 0.5f);

    const float before_nan = offset;
    const float qnan = std::numeric_limits<float>::quiet_NaN();
    tick += 10U;
    EXPECT_EQ(Sdk_Admittance_Step(&st, &params, qnan, 1.0f, tick, &offset), STATUS_ERR_RANGE);
    EXPECT_FLOAT_EQ(offset, before_nan);
    EXPECT_FLOAT_EQ(st.v, 0.0f);
}
