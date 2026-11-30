/*!
    \file       critical_guard.hpp
    \brief      零开销短临界区 RAII 守卫 (C++17)
    \details    1. Cortex-M 下读写 PRIMASK 实现可嵌套关中断，同时兼容任务与 ISR 上下文；
                2. PC 宿主机单测环境下记录嵌套深度，便于断言锁配对无泄漏；
                3. 约定：守卫作用域内只执行极短的定长内存拷贝或状态更新，严禁阻塞或长耗时操作。
*/
#pragma once

#include <cstdint>

namespace plat::sync {

#if defined(__GNUC__) && (defined(__arm__) || defined(__thumb__))
__attribute__((always_inline)) static inline uint32_t getPrimask() noexcept
{
    uint32_t result = 0U;
    __asm__ volatile("MRS %0, primask" : "=r"(result));
    return result;
}

__attribute__((always_inline)) static inline void setPrimask(uint32_t mask) noexcept
{
    __asm__ volatile("MSR primask, %0" : : "r"(mask) : "memory");
}

__attribute__((always_inline)) static inline void disableIrq() noexcept
{
    __asm__ volatile("cpsid i" : : : "memory");
}
#endif

class CriticalGuard final {
public:
    CriticalGuard() noexcept
    {
#if defined(__GNUC__) && (defined(__arm__) || defined(__thumb__))
        saved_mask_ = getPrimask();
        disableIrq();
#else
        saved_mask_ = 0U;
        s_mock_depth_++;
#endif
    }

    ~CriticalGuard() noexcept
    {
#if defined(__GNUC__) && (defined(__arm__) || defined(__thumb__))
        setPrimask(saved_mask_);
#else
        s_mock_depth_--;
#endif
    }

    CriticalGuard(const CriticalGuard&)            = delete;
    CriticalGuard& operator=(const CriticalGuard&) = delete;

#if !(defined(__GNUC__) && (defined(__arm__) || defined(__thumb__)))
    static int  mockDepth() noexcept { return s_mock_depth_; }
    static void resetMockDepth() noexcept { s_mock_depth_ = 0; }
#endif

private:
    uint32_t saved_mask_{0U};

#if !(defined(__GNUC__) && (defined(__arm__) || defined(__thumb__)))
    static inline int s_mock_depth_{0};
#endif
};

} // namespace plat::sync
