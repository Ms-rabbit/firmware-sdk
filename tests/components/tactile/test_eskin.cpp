/*!
    \file       test_eskin.cpp
    \brief      sdk::tactile 电子皮肤矩阵驱动单元测试（扫描时序 / 无死区滤波 / 双缓冲零撕裂 / 去皮 / 多实例）
*/

#include "sdk/tactile/eskin_matrix.hpp"
#include <array>
#include <gtest/gtest.h>
#include <limits>
#include <vector>

namespace {

using namespace sdk::tactile;

struct FakeESkinHw final {
    bool                 init_ok{true};
    uint8_t              selected_row{0xFFU};
    uint8_t              selected_col{0xFFU};
    uint32_t             select_row_calls{0U};
    uint32_t             select_col_calls{0U};
    uint32_t             release_calls{0U};
    std::vector<uint8_t> row_history{};
    std::vector<uint8_t> col_history{};

    /* 模拟 PCB 物理跳线映射，验证物理映射完全留在 BSP 层 */
    uint8_t last_hw_mux_ch{0xFFU};
    static constexpr uint8_t kPcbRowMap[6] = {2U, 1U, 0U, 3U, 4U, 6U};

    static bool opInit(void* ctx) noexcept { return static_cast<FakeESkinHw*>(ctx)->init_ok; }

    static void opSelectRow(void* ctx, uint8_t row) noexcept
    {
        auto* self = static_cast<FakeESkinHw*>(ctx);
        self->selected_row = row;
        self->select_row_calls++;
        self->row_history.push_back(row);
        if (row < 6U)
        {
            self->last_hw_mux_ch = kPcbRowMap[row];
        }
    }

    static void opSelectCol(void* ctx, uint8_t col) noexcept
    {
        auto* self = static_cast<FakeESkinHw*>(ctx);
        self->selected_col = col;
        self->select_col_calls++;
        self->col_history.push_back(col);
    }

    static void opReleaseAll(void* ctx) noexcept
    {
        auto* self = static_cast<FakeESkinHw*>(ctx);
        self->release_calls++;
        self->selected_row = 0xFFU;
        self->selected_col = 0xFFU;
    }

    static constexpr ESkinHwOps_t kOps = {
        &FakeESkinHw::opInit,
        &FakeESkinHw::opSelectRow,
        &FakeESkinHw::opSelectCol,
        &FakeESkinHw::opReleaseAll,
    };
};

TEST(TactileESkinTest, InitValidationAndResetBehavior)
{
    FakeESkinHw hw{};

    /* 非法操作表拒绝初始化 */
    const ESkinHwOps_t bad_ops = {nullptr, nullptr, &FakeESkinHw::opSelectCol, nullptr};
    ESkinMatrix<6U, 6U> bad_skin{bad_ops, &hw};
    EXPECT_FALSE(bad_skin.init());
    EXPECT_FALSE(bad_skin.isInitialized());

    /* hw.init 失败返回 false */
    hw.init_ok = false;
    ESkinMatrix<6U, 6U> skin{FakeESkinHw::kOps, &hw};
    EXPECT_FALSE(skin.init());

    /* 未初始化前野中断安全忽略 */
    skin.onSampleISR(1234U, 1U);
    EXPECT_EQ(skin.frameSequence(), 0U);

    /* 正常初始化：预选通 (0, 0) */
    hw.init_ok = true;
    ASSERT_TRUE(skin.init());
    EXPECT_TRUE(skin.isInitialized());
    EXPECT_EQ(hw.selected_row, 0U);
    EXPECT_EQ(hw.selected_col, 0U);
    EXPECT_EQ(hw.last_hw_mux_ch, 2U); /* 逻辑行 0 经 BSP 映射到物理通道 2 */

    /* reset 释放所有选通并清零状态 */
    const uint32_t rel_before = hw.release_calls;
    skin.reset();
    EXPECT_FALSE(skin.isInitialized());
    EXPECT_EQ(hw.release_calls, rel_before + 1U);
}

TEST(TactileESkinTest, RowMajorScanOrderAndMinimalRowSwitching)
{
    FakeESkinHw         hw{};
    ESkinMatrix<6U, 6U> skin{FakeESkinHw::kOps, &hw};
    ASSERT_TRUE(skin.init());

    hw.select_row_calls = 0U;
    hw.select_col_calls = 0U;
    hw.row_history.clear();
    hw.col_history.clear();

    /* 完整扫描一帧 36 点：每个点喂入 100 + row * 10 + col */
    for (uint8_t r = 0U; r < 6U; ++r)
    {
        for (uint8_t c = 0U; c < 6U; ++c)
        {
            EXPECT_EQ(hw.selected_row, r);
            EXPECT_EQ(hw.selected_col, c);
            skin.onSampleISR(static_cast<uint16_t>(100U + r * 10U + c), 12U);
        }
    }

    /* 仅在每行结束换行时切行（共 6 次：1,2,3,4,5,0），每点切列（36 次） */
    EXPECT_EQ(hw.select_row_calls, 6U);
    EXPECT_EQ(hw.select_col_calls, 36U);
    EXPECT_EQ(hw.selected_row, 0U);
    EXPECT_EQ(hw.selected_col, 0U);
    EXPECT_EQ(skin.frameSequence(), 1U);

    std::array<uint16_t, 36U> out{};
    TactileFrameMeta          meta{};
    ASSERT_TRUE(skin.readFrame(out.data(), out.size(), &meta));
    EXPECT_EQ(meta.frame_seq, 1U);
    EXPECT_EQ(meta.timestamp_ms, 12U);
    EXPECT_EQ(meta.rows, 6U);
    EXPECT_EQ(meta.cols, 6U);
    EXPECT_FALSE(meta.tared);

    for (uint8_t r = 0U; r < 6U; ++r)
    {
        for (uint8_t c = 0U; c < 6U; ++c)
        {
            const uint16_t expected = static_cast<uint16_t>(100U + r * 10U + c);
            EXPECT_EQ(out[static_cast<std::size_t>(r) * 6U + c], expected);
            EXPECT_EQ(skin.filteredAt(r, c), expected);
            EXPECT_EQ(skin.rawAt(r, c), expected);
        }
    }

    /* 越界与短缓冲区保护 */
    EXPECT_FALSE(skin.readFrame(out.data(), 10U));
    EXPECT_EQ(skin.filteredAt(6U, 0U), 0U);
    EXPECT_EQ(skin.rawAt(0U, 6U), 0U);
}

TEST(TactileESkinTest, FirstFrameNoLagAndZeroTruncationDeadband)
{
    FakeESkinHw         hw{};
    ESkinMatrix<2U, 2U> skin{FakeESkinHw::kOps, &hw};
    ASSERT_TRUE(skin.init());

    /* 非法 alpha 均拒绝 */
    EXPECT_FALSE(skin.setLpfAlpha(-0.01f));
    EXPECT_FALSE(skin.setLpfAlpha(1.01f));
    EXPECT_FALSE(skin.setLpfAlpha(std::numeric_limits<float>::quiet_NaN()));
    EXPECT_FALSE(skin.setLpfAlpha(std::numeric_limits<float>::infinity()));
    ASSERT_TRUE(skin.setLpfAlpha(0.3f));
    EXPECT_FLOAT_EQ(skin.lpfAlpha(), 0.3f);

    /* 第 1 帧：初值 97（首帧无冷启动拖尾，直接输出 97） */
    for (int i = 0; i < 4; ++i)
    {
        skin.onSampleISR(97U, 10U);
    }
    EXPECT_EQ(skin.filteredAt(0U, 0U), 97U);

    /* 回归原整型截断死区 Bug：阶跃至 100 后，原代码 (uint16_t)(100*0.3 + 97*0.7) 永远卡死在 97；
       浮点 LPF 状态 + 四舍五入应在有限帧内精确收敛至 100 */
    for (int frame = 0; frame < 15; ++frame)
    {
        for (int i = 0; i < 4; ++i)
        {
            skin.onSampleISR(100U, static_cast<uint32_t>(20 + frame * 10));
        }
    }
    EXPECT_EQ(skin.filteredAt(0U, 0U), 100U);
    EXPECT_EQ(skin.filteredAt(1U, 1U), 100U);
}

TEST(TactileESkinTest, PingPongDoubleBufferPreventsMidScanTearingAndFiresCallback)
{
    struct CallbackCapture {
        ESkinMatrix<2U, 2U>* skin{nullptr};
        FakeESkinHw*         hw{nullptr};
        uint32_t             calls{0U};
        uint32_t             seen_seq{0U};
        uint16_t             seen_first{0U};
        uint8_t              hw_row_at_cb{0xFFU};
        uint8_t              hw_col_at_cb{0xFFU};

        static void onReady(void* ctx) noexcept
        {
            auto* self = static_cast<CallbackCapture*>(ctx);
            self->calls++;
            self->hw_row_at_cb = self->hw->selected_row;
            self->hw_col_at_cb = self->hw->selected_col;
            uint16_t         buf[4]{};
            TactileFrameMeta meta{};
            if (self->skin->readFrame(buf, 4U, &meta))
            {
                self->seen_seq   = meta.frame_seq;
                self->seen_first = buf[0];
            }
        }
    };

    FakeESkinHw         hw{};
    ESkinMatrix<2U, 2U> skin{FakeESkinHw::kOps, &hw};
    ASSERT_TRUE(skin.init());
    ASSERT_TRUE(skin.setLpfAlpha(1.0f)); /* 直通便于观测帧边界值 */

    CallbackCapture cap{&skin, &hw};
    skin.setFrameReadyCallback(&CallbackCapture::onReady, &cap);

    /* 第 1 帧全为 1000 */
    for (int i = 0; i < 4; ++i)
    {
        skin.onSampleISR(1000U, 100U);
    }
    EXPECT_EQ(cap.calls, 1U);
    EXPECT_EQ(cap.seen_seq, 1U);
    EXPECT_EQ(cap.seen_first, 1000U);
    EXPECT_EQ(cap.hw_row_at_cb, 0U); /* 回调触发前已提前切回 (0, 0) 建立电平 */
    EXPECT_EQ(cap.hw_col_at_cb, 0U);

    /* 第 2 帧只扫了一半（前 2 点为 3000）：此时任务层读取整帧必须仍是完整一致的第 1 帧全 1000，绝不撕裂 */
    skin.onSampleISR(3000U, 101U);
    skin.onSampleISR(3000U, 102U);

    uint16_t         frame[4]{};
    uint16_t         raw[4]{};
    TactileFrameMeta meta{};
    ASSERT_TRUE(skin.readFrame(frame, 4U, &meta));
    ASSERT_TRUE(skin.readRawFrame(raw, 4U));
    EXPECT_EQ(meta.frame_seq, 1U);
    for (int i = 0; i < 4; ++i)
    {
        EXPECT_EQ(frame[i], 1000U);
        EXPECT_EQ(raw[i], 1000U);
    }

    /* 完成第 2 帧剩余 2 点 -> 原子切换为全 3000 */
    skin.onSampleISR(3000U, 103U);
    skin.onSampleISR(3000U, 104U);
    EXPECT_EQ(cap.calls, 2U);
    EXPECT_EQ(cap.seen_seq, 2U);
    EXPECT_EQ(cap.seen_first, 3000U);

    ASSERT_TRUE(skin.readFrame(frame, 4U, &meta));
    EXPECT_EQ(meta.frame_seq, 2U);
    EXPECT_EQ(meta.timestamp_ms, 104U);
    for (int i = 0; i < 4; ++i)
    {
        EXPECT_EQ(frame[i], 3000U);
    }
}

TEST(TactileESkinTest, TareBaselineAndNetValues)
{
    FakeESkinHw         hw{};
    ESkinMatrix<2U, 2U> skin{FakeESkinHw::kOps, &hw};
    ASSERT_TRUE(skin.init());
    ASSERT_TRUE(skin.setLpfAlpha(1.0f));

    /* 首帧完成前去皮应失败 */
    EXPECT_FALSE(skin.tare());

    /* 空载基线 [200, 350, 120, 500] */
    const uint16_t base[4] = {200U, 350U, 120U, 500U};
    for (uint16_t v : base)
    {
        skin.onSampleISR(v, 10U);
    }
    ASSERT_TRUE(skin.tare());
    EXPECT_TRUE(skin.isTared());

    /* 施加按压：[650, 350, 100, 1500] -> 净值 [+450, 0, -20, +1000] */
    const uint16_t pressed[4] = {650U, 350U, 100U, 1500U};
    for (uint16_t v : pressed)
    {
        skin.onSampleISR(v, 20U);
    }

    int16_t          net[4]{};
    TactileFrameMeta meta{};
    ASSERT_TRUE(skin.readNetFrame(net, 4U, &meta));
    EXPECT_TRUE(meta.tared);
    EXPECT_EQ(net[0], 450);
    EXPECT_EQ(net[1], 0);
    EXPECT_EQ(net[2], -20);
    EXPECT_EQ(net[3], 1000);
    EXPECT_EQ(skin.netAt(1U, 1U), 1000);

    /* 清除去皮后净值回归原始滤波值 */
    skin.clearTare();
    EXPECT_FALSE(skin.isTared());
    EXPECT_EQ(skin.netAt(1U, 1U), 1500);
}

TEST(TactileESkinTest, MultiInstanceDifferentSizesAreIsolated)
{
    FakeESkinHw         hw_tip{};
    FakeESkinHw         hw_palm{};
    ESkinMatrix<6U, 6U> fingertip{FakeESkinHw::kOps, &hw_tip};
    ESkinMatrix<2U, 4U> palm{FakeESkinHw::kOps, &hw_palm};

    ASSERT_TRUE(fingertip.init());
    ASSERT_TRUE(palm.init());
    ASSERT_TRUE(fingertip.setLpfAlpha(1.0f));
    ASSERT_TRUE(palm.setLpfAlpha(0.5f));

    for (uint16_t i = 0U; i < 36U; ++i)
    {
        fingertip.onSampleISR(static_cast<uint16_t>(500U + i), 100U);
    }
    for (uint16_t i = 0U; i < 8U; ++i)
    {
        palm.onSampleISR(static_cast<uint16_t>(1000U + i), 200U);
    }

    EXPECT_EQ(fingertip.elementCount(), 36U);
    EXPECT_EQ(palm.elementCount(), 8U);
    EXPECT_EQ(fingertip.filteredAt(5U, 5U), 535U);
    EXPECT_EQ(palm.filteredAt(1U, 3U), 1007U);
    EXPECT_TRUE(fingertip.hasNewFrame(0U));
    EXPECT_FALSE(fingertip.hasNewFrame(1U));
}

} // namespace
