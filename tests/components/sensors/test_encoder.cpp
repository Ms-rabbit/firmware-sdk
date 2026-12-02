/*!
    \file       test_encoder.cpp
    \brief      GoogleTest 单元测试：sdk::encoder (精简版多实例 Ma600、自检零副作用、毛刺滤波与 DMA 流水线)
*/
#include <gtest/gtest.h>

#include "fake_ma600_hw.hpp"
#include "sdk/encoder/ma600.hpp"

TEST(Ma600Test, SelfTestZeroSideEffectAndPreservesReg28HighBits)
{
    test::FakeMa600Hw   hw{};
    sdk::encoder::Ma600 enc{test::FakeMa600Hw::kOps, &hw};

    ASSERT_TRUE(enc.init());
    EXPECT_TRUE(hw.cs_high);

    /* 通过通用 readReg 读取产品 ID 并校验寄存器 28 高位 (MTSP=1) 备份/恢复 */
    uint8_t raw_pid = 0U;
    ASSERT_TRUE(enc.readReg(sdk::encoder::ma600_reg::kPid, raw_pid));
    EXPECT_EQ(raw_pid & sdk::encoder::ma600_reg::kPidMask, sdk::encoder::ma600_reg::kExpectedPid);

    ASSERT_TRUE(enc.executeSelfTest());
    EXPECT_EQ(hw.regs[sdk::encoder::ma600_reg::kCtrlDiag], 0x80U);
    EXPECT_FALSE(enc.isInitializedAngle()); /* 自检不得污染首帧基准 */
    EXPECT_EQ(enc.errorCount(), 0U);
    EXPECT_TRUE(enc.isOnline());

    /* 注入异常 FTM 虚拟角度 -> 自检失败且仍复原寄存器 28 */
    hw.ftm_90deg_angle_lsb = 5000U;
    EXPECT_FALSE(enc.executeSelfTest());
    EXPECT_EQ(hw.regs[sdk::encoder::ma600_reg::kCtrlDiag], 0x80U);
    EXPECT_FALSE(enc.isOnline());
}

TEST(Ma600Test, GlitchDisconnectFilterWraparoundAndFaultThreshold)
{
    test::FakeMa600Hw   hw{};
    sdk::encoder::Ma600 enc{test::FakeMa600Hw::kOps, &hw};
    ASSERT_TRUE(enc.init());

    /* 首帧建立 65000 LSB 基准，跨 0° 过零到 500 LSB (环形距离 = 1036 <= 5000) 必须放行 */
    hw.physical_angle_lsb = 65000U;
    auto s1               = enc.readAngle();
    ASSERT_TRUE(s1.is_valid);
    EXPECT_EQ(s1.raw_lsb, 65000U);

    hw.physical_angle_lsb = 500U;
    auto s2               = enc.readAngle();
    ASSERT_TRUE(s2.is_valid);
    EXPECT_EQ(s2.raw_lsb, 500U);

    /* 物理跳变超限 (> 5000) 与断线 (0x0000 / 0xFFFF) 连续 6 次触发 Fault */
    hw.physical_angle_lsb = 20000U;
    for (uint8_t i = 0U; i < 4U; ++i)
    {
        EXPECT_FALSE(enc.readAngle().is_valid);
        EXPECT_TRUE(enc.isOnline());
    }
    hw.physical_angle_lsb = 0xFFFFU;
    EXPECT_FALSE(enc.readAngle().is_valid);
    EXPECT_TRUE(enc.isOnline()); /* 第 5 次仍在容限内 */
    hw.physical_angle_lsb = 0x0000U;
    EXPECT_FALSE(enc.readAngle().is_valid);
    EXPECT_FALSE(enc.isOnline()); /* 第 6 次 > 5 进 Fault */
}

TEST(Ma600Test, PollAtZeroMsWraparoundDmaPipelineAndMultiInstance)
{
    test::FakeMa600Hw hw1{};
    test::FakeMa600Hw hw2{};
    hw1.physical_angle_lsb = 16384U; /* 90 deg */
    hw2.physical_angle_lsb = 32768U; /* 180 deg */

    sdk::encoder::Ma600 enc1{test::FakeMa600Hw::kOps, &hw1, 100U};
    sdk::encoder::Ma600 enc2{test::FakeMa600Hw::kOps, &hw2, 100U};
    ASSERT_TRUE(enc1.init());
    ASSERT_TRUE(enc2.init());

    /* 验证 now_ms == 0 起点不反复重置，100ms 后自动自检，再下一拍启动 DMA 采样 */
    enc1.poll(0U);
    enc1.poll(99U);
    EXPECT_FALSE(enc1.isAsyncBusy());
    enc1.poll(100U); /* 触发 FTM 自检 */
    enc1.poll(101U); /* 触发首次 DMA 采样 */
    EXPECT_TRUE(enc1.isAsyncBusy());
    EXPECT_FALSE(enc1.readAngle().is_valid); /* DMA 忙期间阻塞读被 BusGuard 拒绝 */

    hw1.completeDma(16384U);
    enc1.onDmaCompleteISR();
    EXPECT_FALSE(enc1.isAsyncBusy());
    EXPECT_TRUE(hw1.cs_high);

    sdk::encoder::EncoderReading r1{};
    ASSERT_TRUE(enc1.read(r1));
    EXPECT_NEAR(static_cast<double>(r1.position_urad), 1570796.0, 2.0);
    EXPECT_EQ(r1.timestamp_ms, 101U);

    /* 实例 2 完全独立（含 32 位时间戳回绕自检） */
    const uint32_t t0 = 0xFFFFFFF0U;
    enc2.poll(t0);
    enc2.poll(t0 + 100U);
    enc2.poll(t0 + 101U);
    ASSERT_TRUE(enc2.isAsyncBusy());
    hw2.completeDma(32768U);
    enc2.onDmaCompleteISR();

    sdk::encoder::EncoderReading r2{};
    ASSERT_TRUE(enc2.read(r2));
    EXPECT_NEAR(static_cast<double>(r2.position_urad), 3141592.0, 2.0);
    EXPECT_NE(r1.position_urad, r2.position_urad);
}

TEST(Ma600Test, RetrySelfTestAndNonBlockingStoreBlock0)
{
    test::FakeMa600Hw   hw{};
    sdk::encoder::Ma600 enc{test::FakeMa600Hw::kOps, &hw, 50U};
    ASSERT_TRUE(enc.init());

    /* 1. 首次自检失败后通过 retrySelfTest 恢复 */
    hw.ftm_90deg_angle_lsb = 1000U;
    EXPECT_FALSE(enc.retrySelfTest());
    EXPECT_TRUE(enc.isSelfTestDone());
    EXPECT_FALSE(enc.isSelfTestPassed());
    EXPECT_FALSE(enc.isOnline());

    hw.ftm_90deg_angle_lsb = 16384U;
    EXPECT_TRUE(enc.retrySelfTest());
    EXPECT_TRUE(enc.isSelfTestPassed());
    EXPECT_TRUE(enc.isOnline());

    /* 2. 非阻塞 NVM Block 0 烧录原语（成功与 0x1A 错误位检测） */
    ASSERT_TRUE(enc.writeReg(sdk::encoder::ma600_reg::kBct, 138U));
    ASSERT_TRUE(enc.startStoreBlock0());
    EXPECT_EQ(hw.store_block0_count, 1U);

    uint8_t err_flags = 0xFFU;
    hw.regs[sdk::encoder::ma600_reg::kErrorFlags] = 0x00U;
    EXPECT_TRUE(enc.finishStoreBlock0(err_flags));
    EXPECT_EQ(err_flags, 0x00U);

    hw.regs[sdk::encoder::ma600_reg::kErrorFlags] = 0x80U;
    EXPECT_FALSE(enc.finishStoreBlock0(err_flags));
    EXPECT_EQ(err_flags, 0x80U);
}
