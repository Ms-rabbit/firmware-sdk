#include <cmath>
#include <cstdint>
#include <limits>

#include <gtest/gtest.h>

#include "sdk/motion/admittance_controller.h"
#include "sdk/motion/pid_controller.h"
#include "sdk/motion/quintic_scurve.h"

TEST(SdkMotionAlgosTest, PidClampsOutputHandlesAngleWrapAndRejectsNaN) {
    Sdk_PidController_t pid{};
    pid.kp = 10.0f;
    pid.ki = 2.0f;
    pid.kd = 0.01f;
    pid.tau = 0.02f;
    pid.lim_min = -50.0f;
    pid.lim_max = 50.0f;
    pid.lim_min_int = -20.0f;
    pid.lim_max_int = 20.0f;
    pid.sample_time_s = 0.001f;
    pid.is_angle = true;

    ASSERT_EQ(Sdk_Pid_Init(&pid), STATUS_OK);

    float out = 0.0f;
    /* 355 deg -> 5 deg 最短路径应为 +10 deg */
    ASSERT_EQ(Sdk_Pid_Update(&pid, 5.0f, 355.0f, &out), STATUS_OK);
    EXPECT_FLOAT_EQ(out, 50.0f);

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

TEST(SdkMotionAlgosTest, AdmittanceYieldsHandlesTickWraparoundFreezesOnNaNAndDecays) {
    Sdk_AdmittanceState_t st{};
    Sdk_AdmittanceParams_t params{};
    params.mass_m = 0.002f;
    params.damp_b = 0.05f;
    params.stiff_k = 0.0f;
    params.lpf_alpha = 0.50f;
    params.max_vel_deg_s = 90.0f;
    params.max_offset_deg = 15.0f;
    params.dt_max_s = 0.030f;

    /* 测试 uint32_t 49.7 天回绕边界 */
    uint32_t tick = 0xFFFFFFF0U;
    ASSERT_EQ(Sdk_Admittance_Reset(&st, tick), STATUS_OK);

    float offset = 0.0f;
    for (int i = 0; i < 20; ++i) {
        tick += 10U;
        ASSERT_EQ(Sdk_Admittance_Step(&st, &params, 6.0f, 1.0f, tick, &offset), STATUS_OK);
    }
    EXPECT_GT(offset, 0.5f);
    EXPECT_LE(offset, params.max_offset_deg);

    /* NaN 输入应冻结位置不回弹并返回 STATUS_ERR_RANGE */
    const float before_nan = offset;
    const float qnan = std::numeric_limits<float>::quiet_NaN();
    tick += 10U;
    EXPECT_EQ(Sdk_Admittance_Step(&st, &params, qnan, 1.0f, tick, &offset), STATUS_ERR_RANGE);
    EXPECT_FLOAT_EQ(offset, before_nan);
    EXPECT_FLOAT_EQ(st.v, 0.0f);

    /* 平滑斜坡衰减回零 */
    for (int i = 0; i < 200; ++i) {
        tick += 10U;
        ASSERT_EQ(Sdk_Admittance_DecayToZero(&st, 20.0f, 0.030f, tick, &offset), STATUS_OK);
    }
    EXPECT_FLOAT_EQ(offset, 0.0f);
}
