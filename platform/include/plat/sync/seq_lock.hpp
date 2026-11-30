/*!
    \file       seq_lock.hpp
    \brief      单写者多读者无锁序列锁黑板 (C++17)
    \details    1. 写者单核单点发布快照，零关中断阻塞（奇数序列表示写入中，偶数稳定可读）；
                2. 读者无锁自旋校验一致快照，设置最大重试次数并在极端抢占下退避至短临界区，
                   保证最坏执行时间 (WCET) 严格有界；
                3. 全静态零堆分配，要求值类型平凡可拷贝 (trivially copyable)。
*/
#pragma once

#include "plat/sync/critical_guard.hpp"
#include <atomic>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace plat::sync {

template <typename T>
class SeqLock final {
    static_assert(std::is_trivially_copyable_v<T>, "SeqLock<T> requires a trivially copyable type");

public:
    static constexpr uint8_t kMaxReadRetries = 8U;

    SeqLock() noexcept                 = default;
    SeqLock(const SeqLock&)            = delete;
    SeqLock& operator=(const SeqLock&) = delete;

    /*! \brief 复位序列号与内部快照为默认值（初始化阶段调用） */
    void reset() noexcept
    {
        CriticalGuard guard;
        seq_.store(0U, std::memory_order_relaxed);
        storage_ = T{};
    }

    /*! \brief 单写者原子发布完整快照 */
    void publish(const T& value) noexcept
    {
        const uint32_t s = seq_.load(std::memory_order_relaxed);
        seq_.store(s + 1U, std::memory_order_release);
        std::atomic_thread_fence(std::memory_order_release);
        std::memcpy(&storage_, &value, sizeof(T));
        seq_.store(s + 2U, std::memory_order_release);
    }

    /*! \brief 单次无锁尝试读取一致快照（成功返回 true；并发写入冲突返回 false） */
    bool tryRead(T& out_value) const noexcept
    {
        const uint32_t s1 = seq_.load(std::memory_order_acquire);
        if ((s1 & 1U) != 0U)
        {
            return false;
        }
        std::memcpy(&out_value, &storage_, sizeof(T));
        std::atomic_thread_fence(std::memory_order_acquire);
        const uint32_t s2 = seq_.load(std::memory_order_relaxed);
        return (s1 == s2);
    }

    /*! \brief 读者无锁读取一致快照（连续冲突超过 kMaxReadRetries 后退避至短临界区兜底） */
    void read(T& out_value) const noexcept
    {
        for (uint8_t attempt = 0U; attempt < kMaxReadRetries; ++attempt)
        {
            if (tryRead(out_value))
            {
                return;
            }
        }

        CriticalGuard guard;
        std::memcpy(&out_value, &storage_, sizeof(T));
    }

private:
    std::atomic<uint32_t> seq_{0U};
    T                     storage_{};
};

} // namespace plat::sync
