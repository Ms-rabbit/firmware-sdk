/*!
    \file       test_strain.cpp
    \brief      GoogleTest 单元测试：sdk::strain (二分调零、1D 卡尔曼数值等价、去皮、故障诊断与多实例)
*/
#include <gtest/gtest.h>

#include "fake_strain_hw.hpp"
#include "sdk/strain/strain_bridge.hpp"

TEST(StrainBridgeTest, BinaryCalibrationConvergesAndTareComputesSignedNet)
{
    test::FakeStrainHw            hw{};
    sdk::strain::StrainBridge<4U> bridge{test::FakeStrainHw::kOps, &hw, 5U};

    ASSERT_TRUE(bridge.init(true));
    EXPECT_TRUE(bridge.isAllCalibrated());

    /* 4 个不平衡初值通道均应通过 12 步二分调零收敛至 2048 ± 2 LSB */
    for (uint8_t ch = 0U; ch < 4U; ++ch)
    {
        sdk::strain::StrainReading r{};
        ASSERT_TRUE(bridge.readChannel(ch, r));
        EXPECT_TRUE(r.calibrated);
        EXPECT_EQ(r.error, sdk::strain::StrainError::None);
        EXPECT_NEAR(r.filtered_lsb, 2048, 2);
        EXPECT_EQ(r.net_lsb, 0);
    }

    /* 施加正向阶跃载荷，验证 1D 标量卡尔曼平滑收敛与有符号净受力 */
    bridge.feedRawSample(0U, 2248U);
    bridge.update();
    /* 首拍解析解：P_pred = 1.001, K = 1.001 / 2.371 = 0.4221847 -> x 约 2048 + 84.4 = 2132 */
    const uint16_t step1 = bridge.getFiltered(0U);
    EXPECT_GE(step1, 2130U);
    EXPECT_LE(step1, 2135U);
    EXPECT_GT(bridge.getNet(0U), 80);

    /* 稳态时间常数 tau ≈ sqrt(R/Q) ≈ 37 拍，200 拍 (> 5*tau) 应收敛至目标值 ±2 LSB */
    for (int i = 0; i < 200; ++i)
    {
        bridge.update();
    }
    EXPECT_NEAR(bridge.getFiltered(0U), 2248, 2);

    /* 软件去皮后净受力归零，卸载回 2048 后净受力收敛至约 -200 LSB */
    bridge.tare(0U);
    EXPECT_EQ(bridge.getNet(0U), 0);
    bridge.feedRawSample(0U, 2048U);
    for (int i = 0; i < 200; ++i)
    {
        bridge.update();
    }
    EXPECT_LT(bridge.getNet(0U), -190);
}

TEST(StrainBridgeTest, ErrorDiagnosisAndMultiInstanceIsolation)
{
    test::FakeStrainHw            hw_a{};
    test::FakeStrainHw            hw_b{};
    sdk::strain::StrainBridge<2U> bridge_a{test::FakeStrainHw::kOps, &hw_a, 1U};
    sdk::strain::StrainBridge<4U> bridge_b{test::FakeStrainHw::kOps, &hw_b, 1U};

    /* 延迟校准模式：初始化后通道应为 Uncalibrated */
    ASSERT_TRUE(bridge_a.init(false));
    EXPECT_FALSE(bridge_a.isAllCalibrated());
    EXPECT_EQ(bridge_a.getError(0U), sdk::strain::StrainError::Uncalibrated);

    /* 欠幅 / 溢出故障检测 */
    bridge_a.feedRawSample(0U, 8U);
    bridge_a.feedRawSample(1U, 4090U);
    bridge_a.checkErrors();
    EXPECT_EQ(bridge_a.getError(0U), sdk::strain::StrainError::Underflow);
    EXPECT_EQ(bridge_a.getError(1U), sdk::strain::StrainError::Overflow);

    /* 硬件 DAC 写入故障应标记 StrainError::Hardware 且不影响另一独立实例 bridge_b */
    hw_a.fail_dac_write = true;
    EXPECT_FALSE(bridge_a.calibrateChannel(0U));
    EXPECT_EQ(bridge_a.getError(0U), sdk::strain::StrainError::Hardware);

    ASSERT_TRUE(bridge_b.init(true));
    EXPECT_TRUE(bridge_b.isAllCalibrated());
    EXPECT_EQ(bridge_b.channelCount(), 4U);
    EXPECT_FALSE(bridge_a.isAllCalibrated());
}
