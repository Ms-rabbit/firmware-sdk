/*!
    \file       static_ring_queue.hpp
    \brief      固定容量零堆环形 FIFO 队列 (C++17)
    \details    纯数据结构，零同步/中断依赖；跨上下文使用时由调用方自行加锁保护。
*/
#pragma once

#include <cstddef>
#include <type_traits>

namespace plat::container {

template <typename T, std::size_t Capacity>
class StaticRingQueue final {
    static_assert(Capacity > 0U, "StaticRingQueue Capacity must be > 0");
    static_assert(std::is_default_constructible_v<T> && std::is_copy_assignable_v<T>,
                  "StaticRingQueue<T> requires default-constructible and copy-assignable type");

public:
    StaticRingQueue() noexcept                         = default;
    StaticRingQueue(const StaticRingQueue&)            = delete;
    StaticRingQueue& operator=(const StaticRingQueue&) = delete;

    /*! \brief 清空全部元素 */
    void clear() noexcept
    {
        head_  = 0U;
        tail_  = 0U;
        count_ = 0U;
    }

    bool empty() const noexcept { return count_ == 0U; }
    bool full() const noexcept { return count_ >= Capacity; }
    std::size_t size() const noexcept { return count_; }
    static constexpr std::size_t capacity() noexcept { return Capacity; }

    /*! \brief 队尾入队（队列已满时返回 false 且不覆盖旧数据） */
    bool push(const T& item) noexcept
    {
        if (count_ >= Capacity)
        {
            return false;
        }
        buf_[tail_] = item;
        tail_       = (tail_ + 1U) % Capacity;
        count_++;
        return true;
    }

    /*! \brief 只读查看队头元素不出队（空队返回 false） */
    bool peek(T& out_item) const noexcept
    {
        if (count_ == 0U)
        {
            return false;
        }
        out_item = buf_[head_];
        return true;
    }

    /*! \brief 队头出队（空队返回 false） */
    bool pop(T& out_item) noexcept
    {
        if (count_ == 0U)
        {
            return false;
        }
        out_item = buf_[head_];
        head_    = (head_ + 1U) % Capacity;
        count_--;
        return true;
    }

private:
    T           buf_[Capacity]{};
    std::size_t head_{0U};
    std::size_t tail_{0U};
    std::size_t count_{0U};
};

} // namespace plat::container
