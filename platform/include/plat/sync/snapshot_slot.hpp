/*!
    \file       snapshot_slot.hpp
    \brief      短临界区保护的多写者原子快照槽 (C++17)
    \details    零堆分配，通过 CriticalGuard 保证多字段结构体的整块原子发布与读取，
                并维护显式有效标志 (isValid)，适合多写者、ISR 写入或需区分未初始化态的场景。
*/
#pragma once

#include "plat/sync/critical_guard.hpp"
#include <type_traits>

namespace plat::sync {

template <typename T>
class SnapshotSlot final {
    static_assert(std::is_default_constructible_v<T> && std::is_copy_assignable_v<T>,
                  "SnapshotSlot<T> requires default-constructible and copy-assignable type");

public:
    SnapshotSlot() noexcept                      = default;
    SnapshotSlot(const SnapshotSlot&)            = delete;
    SnapshotSlot& operator=(const SnapshotSlot&) = delete;

    /*! \brief 复位内部数据并将有效标志清零 */
    void reset() noexcept
    {
        CriticalGuard guard;
        data_  = T{};
        valid_ = false;
    }

    /*! \brief 原子写入最新快照并置有效 */
    void publish(const T& value) noexcept
    {
        CriticalGuard guard;
        data_  = value;
        valid_ = true;
    }

    /*! \brief 原子读取当前快照（返回 true 表示已发布有效数据；false 表示尚未发布或已复位） */
    bool read(T& out_value) const noexcept
    {
        CriticalGuard guard;
        if (!valid_)
        {
            return false;
        }
        out_value = data_;
        return true;
    }

    /*! \brief 查询当前槽位是否持有有效快照 */
    bool isValid() const noexcept
    {
        CriticalGuard guard;
        return valid_;
    }

private:
    T    data_{};
    bool valid_{false};
};

} // namespace plat::sync
