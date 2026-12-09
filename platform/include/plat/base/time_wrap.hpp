/*!
    \file       time_wrap.hpp
    \brief      无符号时间戳与序列号回绕安全比较工具 (C++17)
    \details    用于 32 位毫秒/微秒时钟及 16 位报文序列号的跨零回绕安全比较。
                纯 constexpr 无状态算子，零硬件与时钟源依赖。
*/
#pragma once

#include <cstdint>

namespace plat::base {

/*!
    \brief  判断当前时刻是否已到达或超过目标时刻 (半窗 2^31 兼容 32-bit 溢出回绕)
*/
constexpr bool isTimeDue(uint32_t now, uint32_t due) noexcept {
    return static_cast<int32_t>(now - due) >= 0;
}

/*!
    \brief  计算两个无符号时刻间的正向流逝时间 (now - past，兼容 32-bit 回绕)
*/
constexpr uint32_t elapsedSince(uint32_t now, uint32_t past) noexcept {
    return static_cast<uint32_t>(now - past);
}

/*!
    \brief  判断自 start 起经过的时间是否已达到或超过 timeout (兼容 32-bit 回绕)
*/
constexpr bool isExpired(uint32_t now, uint32_t start, uint32_t timeout) noexcept {
    return elapsedSince(now, start) >= timeout;
}

/*!
    \brief  计算 16 位无符号序列号的有符号距离 (a - b，半窗 ±32767 兼容回绕)
*/
constexpr int16_t seqDiff16(uint16_t a, uint16_t b) noexcept {
    return static_cast<int16_t>(a - b);
}

/*!
    \brief  判断 16 位序列号 candidate 是否严格新于 reference (半窗回绕安全)
*/
constexpr bool isSeqNewer16(uint16_t candidate, uint16_t reference) noexcept {
    return seqDiff16(candidate, reference) > 0;
}

}  // namespace plat::base
