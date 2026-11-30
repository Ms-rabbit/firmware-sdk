/*!
    \file       test_container.cpp
    \brief      GoogleTest 单元测试：plat::container (StaticRingQueue)
*/
#include <gtest/gtest.h>

#include "plat/container/static_ring_queue.hpp"
#include <cstdint>

TEST(StaticRingQueueTest, FifoOrderingPeekFullAndEmptyBounds)
{
    plat::container::StaticRingQueue<uint32_t, 3U> q{};

    EXPECT_TRUE(q.empty());
    EXPECT_FALSE(q.full());
    EXPECT_EQ(q.size(), 0U);
    EXPECT_EQ(q.capacity(), 3U);

    uint32_t val = 999U;
    EXPECT_FALSE(q.peek(val));
    EXPECT_FALSE(q.pop(val));
    EXPECT_EQ(val, 999U);

    EXPECT_TRUE(q.push(10U));
    EXPECT_TRUE(q.push(20U));
    EXPECT_TRUE(q.push(30U));
    EXPECT_TRUE(q.full());
    EXPECT_EQ(q.size(), 3U);
    EXPECT_FALSE(q.push(40U)); /* 满队拒收，不覆盖旧数据 */

    EXPECT_TRUE(q.peek(val));
    EXPECT_EQ(val, 10U);
    EXPECT_EQ(q.size(), 3U); /* peek 不出队 */

    EXPECT_TRUE(q.pop(val));
    EXPECT_EQ(val, 10U);
    EXPECT_TRUE(q.pop(val));
    EXPECT_EQ(val, 20U);
    EXPECT_TRUE(q.pop(val));
    EXPECT_EQ(val, 30U);
    EXPECT_TRUE(q.empty());
    EXPECT_FALSE(q.pop(val));
}

TEST(StaticRingQueueTest, MultiCycleWraparoundAndClear)
{
    plat::container::StaticRingQueue<uint32_t, 4U> q{};
    uint32_t                                       out = 0U;

    /* 连续回绕推进 50 次，验证 FIFO 顺序严格一致 */
    for (uint32_t round = 0U; round < 25U; ++round)
    {
        const uint32_t base = round * 10U;
        ASSERT_TRUE(q.push(base + 1U));
        ASSERT_TRUE(q.push(base + 2U));
        ASSERT_TRUE(q.pop(out));
        EXPECT_EQ(out, base + 1U);
        ASSERT_TRUE(q.push(base + 3U));
        ASSERT_TRUE(q.pop(out));
        EXPECT_EQ(out, base + 2U);
        ASSERT_TRUE(q.pop(out));
        EXPECT_EQ(out, base + 3U);
        EXPECT_TRUE(q.empty());
    }

    ASSERT_TRUE(q.push(77U));
    ASSERT_TRUE(q.push(88U));
    q.clear();
    EXPECT_TRUE(q.empty());
    EXPECT_EQ(q.size(), 0U);
    EXPECT_FALSE(q.pop(out));
}

TEST(StaticRingQueueTest, SingleElementCapacityWorksCorrectly)
{
    plat::container::StaticRingQueue<int32_t, 1U> q{};
    int32_t                                       v = 0;

    EXPECT_TRUE(q.push(-5));
    EXPECT_TRUE(q.full());
    EXPECT_FALSE(q.push(-6));
    EXPECT_TRUE(q.peek(v));
    EXPECT_EQ(v, -5);
    EXPECT_TRUE(q.pop(v));
    EXPECT_EQ(v, -5);
    EXPECT_TRUE(q.empty());
    EXPECT_TRUE(q.push(42));
    EXPECT_TRUE(q.pop(v));
    EXPECT_EQ(v, 42);
}
