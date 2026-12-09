/*!
    \file       test_sync.cpp
    \brief      GoogleTest 单元测试：plat::sync (CriticalGuard / SeqLock / SnapshotSlot)
*/
#include <gtest/gtest.h>

#include "plat/sync/critical_guard.hpp"
#include "plat/sync/seq_lock.hpp"
#include "plat/sync/snapshot_slot.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <thread>

namespace {

struct TelemetryFrame {
    uint32_t a{0U};
    uint32_t b{0U};
    uint32_t c{0U};
};

} // namespace

TEST(CriticalGuardTest, TracksNestedScopesAndRestoresToZero)
{
    plat::sync::CriticalGuard::resetMockDepth();
    EXPECT_EQ(plat::sync::CriticalGuard::mockDepth(), 0);

    {
        plat::sync::CriticalGuard outer{};
        EXPECT_EQ(plat::sync::CriticalGuard::mockDepth(), 1);
        {
            plat::sync::CriticalGuard inner{};
            EXPECT_EQ(plat::sync::CriticalGuard::mockDepth(), 2);
        }
        EXPECT_EQ(plat::sync::CriticalGuard::mockDepth(), 1);
    }
    EXPECT_EQ(plat::sync::CriticalGuard::mockDepth(), 0);
}

TEST(SeqLockTest, PublishReadAndResetSemantics)
{
    plat::sync::SeqLock<TelemetryFrame> lock{};
    TelemetryFrame                      out{99U, 99U, 99U};

    /* 初始读出默认零初始化值 */
    lock.read(out);
    EXPECT_EQ(out.a, 0U);
    EXPECT_EQ(out.b, 0U);
    EXPECT_EQ(out.c, 0U);

    lock.publish(TelemetryFrame{10U, 20U, 30U});
    EXPECT_TRUE(lock.tryRead(out));
    EXPECT_EQ(out.a, 10U);
    EXPECT_EQ(out.b, 20U);
    EXPECT_EQ(out.c, 30U);

    /* 覆盖发布与复位清零 */
    lock.publish(TelemetryFrame{100U, 200U, 300U});
    lock.read(out);
    EXPECT_EQ(out.b, 200U);

    lock.reset();
    lock.read(out);
    EXPECT_EQ(out.a, 0U);
    EXPECT_EQ(out.b, 0U);
    EXPECT_EQ(out.c, 0U);
}

TEST(SeqLockTest, ConcurrentSingleWriterMultiReaderNeverTears)
{
#if defined(__GLIBCXX__) && !defined(_GLIBCXX_HAS_GTHREADS)
    GTEST_SKIP()
        << "std::thread unavailable on legacy MinGW win32 thread model (use posix or GCC 13+ UCRT)";
#else
    plat::sync::SeqLock<TelemetryFrame> lock{};
    lock.publish(TelemetryFrame{0U, 0U, ~0U});

    std::atomic<bool>     done{false};
    std::atomic<uint32_t> ready_readers{0U};
    std::atomic<uint64_t> torn_reads{0U};
    std::atomic<uint64_t> valid_reads{0U};

    auto reader_fn = [&]() {
        ready_readers.fetch_add(1U, std::memory_order_release);
        TelemetryFrame snap{};
        while (!done.load(std::memory_order_relaxed))
        {
            if (lock.tryRead(snap))
            {
                if ((snap.b != (snap.a * 3U)) || (snap.c != ~snap.a))
                {
                    torn_reads.fetch_add(1U, std::memory_order_relaxed);
                }
                valid_reads.fetch_add(1U, std::memory_order_relaxed);
            }
        }
    };

    std::thread r1(reader_fn);
    std::thread r2(reader_fn);

    /* 等待 2 个读者线程均启动就绪后再开始高频写入，并设置 5 秒超时上限防止挂死 CI */
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while ((ready_readers.load(std::memory_order_acquire) < 2U) &&
           (std::chrono::steady_clock::now() < deadline))
    {
        std::this_thread::yield();
    }
    const uint32_t ready_count = ready_readers.load(std::memory_order_acquire);

    if (ready_count == 2U)
    {
        for (uint32_t i = 1U; i <= 50000U; ++i)
        {
            lock.publish(TelemetryFrame{i, i * 3U, ~i});
        }
    }

    done.store(true, std::memory_order_relaxed);
    r1.join();
    r2.join();

    ASSERT_EQ(ready_count, 2U) << "Timed out waiting for reader threads to start";

    EXPECT_EQ(torn_reads.load(), 0U);
    EXPECT_GT(valid_reads.load(), 0U);

    TelemetryFrame final_snap{};
    ASSERT_TRUE(lock.tryRead(final_snap));
    EXPECT_EQ(final_snap.a, 50000U);
    EXPECT_EQ(final_snap.b, 150000U);
    EXPECT_EQ(final_snap.c, ~50000U);
#endif
}

TEST(SnapshotSlotTest, ValidFlagPublishOverwriteAndReset)
{
    plat::sync::CriticalGuard::resetMockDepth();
    plat::sync::SnapshotSlot<TelemetryFrame> slot{};
    TelemetryFrame                           out{7U, 8U, 9U};

    /* 未发布前 isValid() == false，read() 返回 false 且不覆盖 out */
    EXPECT_FALSE(slot.isValid());
    EXPECT_FALSE(slot.read(out));
    EXPECT_EQ(out.a, 7U);

    slot.publish(TelemetryFrame{1U, 2U, 3U});
    EXPECT_TRUE(slot.isValid());
    ASSERT_TRUE(slot.read(out));
    EXPECT_EQ(out.a, 1U);
    EXPECT_EQ(out.b, 2U);
    EXPECT_EQ(out.c, 3U);

    slot.publish(TelemetryFrame{4U, 5U, 6U});
    ASSERT_TRUE(slot.read(out));
    EXPECT_EQ(out.c, 6U);

    slot.reset();
    EXPECT_FALSE(slot.isValid());
    EXPECT_FALSE(slot.read(out));
    EXPECT_EQ(plat::sync::CriticalGuard::mockDepth(), 0);
}
