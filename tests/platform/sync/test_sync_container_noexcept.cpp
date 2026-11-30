/*!
    \file       test_sync_container_noexcept.cpp
    \brief      C++17 (-fno-exceptions -fno-rtti -Wall -Wextra -Werror) 头文件门禁校验
*/
#include "plat/container/static_ring_queue.hpp"
#include "plat/sync/critical_guard.hpp"
#include "plat/sync/seq_lock.hpp"
#include "plat/sync/snapshot_slot.hpp"
#include <cstdint>
#include <cstdio>

struct SamplePayload {
    uint32_t seq{0U};
    int32_t  value{0};
};

int main()
{
    plat::sync::CriticalGuard::resetMockDepth();
    {
        plat::sync::CriticalGuard g{};
        if (plat::sync::CriticalGuard::mockDepth() != 1)
        {
            return 1;
        }
    }

    plat::sync::SeqLock<SamplePayload> seq{};
    seq.publish(SamplePayload{1U, -42});
    SamplePayload out{};
    seq.read(out);
    if ((out.seq != 1U) || (out.value != -42))
    {
        return 2;
    }

    plat::sync::SnapshotSlot<SamplePayload> slot{};
    slot.publish(SamplePayload{2U, 99});
    if (!slot.read(out) || (out.value != 99))
    {
        return 3;
    }

    plat::container::StaticRingQueue<uint32_t, 4U> q{};
    if (!q.push(7U))
    {
        return 4;
    }
    uint32_t v = 0U;
    if (!q.peek(v) || (v != 7U) || !q.pop(v) || (v != 7U))
    {
        return 5;
    }

    std::puts("PASS: test_sync_container_noexcept");
    return 0;
}
