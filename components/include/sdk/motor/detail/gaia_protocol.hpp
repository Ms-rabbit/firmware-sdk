/*!
    \file       gaia_protocol.hpp
    \brief      Gaia 20 字节私有串口协议无状态编解码与 Q7/Q15 量化换算（内部子模块）
    \details    合并原 GaiaUnits + GaiaProtocolCodec，移除无成员变量空壳类，全部为纯函数。
*/
#pragma once

#include "sdk/motor/motor_types.hpp"
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace sdk::motor::detail::gaia_protocol {

/* 1. 帧格式、指令与寄存器常量 */
inline constexpr uint8_t     kHeader0            = 0x55U;
inline constexpr uint8_t     kHeader1            = 0xAAU;
inline constexpr std::size_t kFrameLen           = 20U;
inline constexpr uint32_t    kCanIdConfig        = 0x000000A0U;
inline constexpr float       kDefaultPosSpeedRpm = 1000.0f;

inline constexpr uint8_t     kCmdEnable          = 1U;
inline constexpr uint8_t     kCmdDisable         = 2U;
inline constexpr uint8_t     kCmdSetRef          = 3U;

inline constexpr uint8_t     kRegMode            = 7U;
inline constexpr uint8_t     kRegInfo4           = 17U;
inline constexpr uint8_t     kRegMaxCur          = 18U;
inline constexpr uint8_t     kRegInfo6           = 25U;
inline constexpr uint8_t     kRegSpdLimit        = 30U;

inline constexpr uint8_t     kModeVelocity       = 1U;
inline constexpr uint8_t     kModePosition       = 2U;
inline constexpr uint8_t     kModeCurrent        = 3U;

/* 2. Q7 / Q15 量化换算（物理量 urad / urad/s / mA <-> 线缆定点） */
inline constexpr float kQ7Scale     = 128.0f;
inline constexpr float kQ15Max      = 32767.0f;
inline constexpr float kMaxRpm      = 50000.0f;
inline constexpr float kMaxAmp      = 5.625f;
inline constexpr float kRadPerDeg   = 0.017453292519943295f;
inline constexpr float kDegPerRad   = 57.29577951308232f;
inline constexpr float kRpmPerRadS  = 9.549296585513721f;
inline constexpr float kRadSPerRpm  = 0.10471975511965977f;

inline int16_t clampToInt16(float scaled) noexcept
{
    if (scaled >= 32767.0f)  { return 32767; }
    if (scaled <= -32768.0f) { return -32768; }
    return static_cast<int16_t>(std::round(scaled));
}

inline float   q7ToFloat(int16_t q7) noexcept  { return static_cast<float>(q7) / kQ7Scale; }
inline int16_t degToQ7(float deg) noexcept     { return clampToInt16(deg * kQ7Scale); }
inline int16_t rpmToQ15(float rpm) noexcept    { return clampToInt16((rpm / kMaxRpm) * kQ15Max); }
inline float   q15ToRpm(int16_t q15) noexcept  { return (static_cast<float>(q15) / kQ15Max) * kMaxRpm; }
inline int16_t ampToQ15(float amp) noexcept    { return clampToInt16((amp / kMaxAmp) * kQ15Max); }
inline float   q15ToAmp(int16_t q15) noexcept  { return (static_cast<float>(q15) / kQ15Max) * kMaxAmp; }

inline float uradToDeg(int32_t urad) noexcept    { return (static_cast<float>(urad) * kDegPerRad) / 1e6f; }
inline float uradsToRpm(int32_t urad_s) noexcept { return (static_cast<float>(urad_s) / 1e6f) * kRpmPerRadS; }
inline float maToAmp(int32_t ma) noexcept        { return static_cast<float>(ma) / 1000.0f; }

inline int32_t q7ToUrad(int16_t q7) noexcept
{
    return static_cast<int32_t>(std::round(q7ToFloat(q7) * kRadPerDeg * 1e6f));
}

inline int32_t q15ToUrads(int16_t q15) noexcept
{
    const float urads = q15ToRpm(q15) * kRadSPerRpm * 1e6f;
    if (urads >= 2147483520.0f)  { return INT32_MAX; }
    if (urads <= -2147483520.0f) { return INT32_MIN; }
    return static_cast<int32_t>(std::round(urads));
}

inline int32_t q15ToMa(int16_t q15) noexcept
{
    return static_cast<int32_t>(std::round(q15ToAmp(q15) * 1000.0f));
}

/* 3. 无状态 20 字节帧编解码与 CRC-16 */
enum class ParseResult : uint8_t {
    FrameOk = 0U,
    NeedMoreData,
    CrcError,
    NoFrameHeader,
};

struct ParseOutput {
    std::size_t consumed{0U};
    uint8_t     index{0U};
    uint8_t     payload[8]{};
};

uint16_t    calculateCrc(const uint8_t* data, std::size_t len) noexcept;
std::size_t packCommandFrame(uint8_t        dev_id,
                             const Command& cmd,
                             uint8_t*       frame,
                             float          position_speed_rpm = kDefaultPosSpeedRpm) noexcept;
std::size_t packPositionFrame(uint8_t  dev_id,
                              float    deg,
                              uint8_t* frame,
                              float    speed_rpm = kDefaultPosSpeedRpm) noexcept;
std::size_t packVelocityFrame(uint8_t dev_id, float rpm, uint8_t* frame) noexcept;
std::size_t packControlFrame(uint8_t  dev_id,
                             uint8_t  cmd,
                             float    pos_deg,
                             float    speed_rpm,
                             float    cur_a,
                             uint8_t* frame) noexcept;
std::size_t packStopFrame(uint8_t dev_id, uint8_t* frame) noexcept;
std::size_t packConfigRead(uint8_t dev_id, uint8_t index, uint8_t* frame) noexcept;
std::size_t packConfigWrite16(uint8_t dev_id, uint8_t index, uint16_t value_q15, uint8_t* frame) noexcept;
ParseResult unpackFeedback(const uint8_t* buf, std::size_t len, ParseOutput& out) noexcept;

} // namespace sdk::motor::detail::gaia_protocol
