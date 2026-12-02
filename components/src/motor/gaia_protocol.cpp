/*!
    \file       gaia_protocol.cpp
    \brief      Gaia 20 字节私有串口协议无状态编解码实现（复用 plat::base::ByteOrder）
*/
#include "sdk/motor/detail/gaia_protocol.hpp"
#include "plat/base/byte_order.h"
#include <cmath>
#include <cstring>

namespace sdk::motor::detail::gaia_protocol {

namespace {

bool isValidDeviceId(uint8_t dev_id) noexcept
{
    return ((dev_id >= 1U) && (dev_id <= 0x9FU)) || (dev_id == 0xFFU);
}

void initHeader(uint8_t* buf, uint32_t can_id) noexcept
{
    std::memset(buf, 0, kFrameLen);
    buf[0] = kHeader0;
    buf[1] = kHeader1;
    buf[2] = 0U;
    buf[3] = static_cast<uint8_t>(kFrameLen);
    ByteOrder_WriteLE32(buf + 4U, can_id);
}

float clampFloat(float v, float lo, float hi) noexcept
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

} // namespace

uint16_t calculateCrc(const uint8_t* data, std::size_t len) noexcept
{
    if (data == nullptr)
    {
        return 0U;
    }
    uint16_t crc = 0xFFFFU;
    for (std::size_t i = 0U; i < len; ++i)
    {
        crc ^= static_cast<uint16_t>(data[i]) << 8U;
        for (unsigned int k = 0U; k < 8U; ++k)
        {
            if ((crc & 0x8000U) != 0U)
            {
                crc = static_cast<uint16_t>((crc << 1U) ^ 0x1021U);
            }
            else
            {
                crc = static_cast<uint16_t>(crc << 1U);
            }
        }
    }
    return crc;
}

ParseResult unpackFeedback(const uint8_t* buf, std::size_t len, ParseOutput& out) noexcept
{
    if (buf == nullptr)
    {
        return ParseResult::NoFrameHeader;
    }
    if (len < kFrameLen)
    {
        return ParseResult::NeedMoreData;
    }

    if ((buf[0] != kHeader0) || (buf[1] != kHeader1) || (buf[2] != 0U) || (buf[3] != kFrameLen))
    {
        return ParseResult::NoFrameHeader;
    }

    if ((buf[4] != 0U) || (buf[7] != 0U) || (buf[18] != 0U) || (buf[19] != 0U))
    {
        return ParseResult::NoFrameHeader;
    }

    const uint16_t expected_crc = ByteOrder_ReadLE16(buf + 16U);
    if (calculateCrc(buf + 4U, 12U) != expected_crc)
    {
        return ParseResult::CrcError;
    }

    out.consumed = kFrameLen;
    out.index    = buf[6];
    std::memcpy(out.payload, buf + 8U, sizeof(out.payload));
    return ParseResult::FrameOk;
}

std::size_t packConfigRead(uint8_t dev_id, uint8_t index, uint8_t* frame) noexcept
{
    if ((frame == nullptr) || !isValidDeviceId(dev_id))
    {
        return 0U;
    }
    initHeader(frame, kCanIdConfig);
    frame[8] = dev_id;
    frame[9] = index;
    ByteOrder_WriteLE16(frame + 16U, calculateCrc(frame + 4U, 12U));
    return kFrameLen;
}

std::size_t packConfigWrite16(uint8_t dev_id, uint8_t index, uint16_t value_q15, uint8_t* frame) noexcept
{
    if ((frame == nullptr) || !isValidDeviceId(dev_id))
    {
        return 0U;
    }
    initHeader(frame, kCanIdConfig);
    frame[8] = dev_id;
    frame[9] = index;
    ByteOrder_WriteLE16(frame + 12U, value_q15);
    ByteOrder_WriteLE16(frame + 16U, calculateCrc(frame + 4U, 12U));
    return kFrameLen;
}

std::size_t packControlFrame(uint8_t  dev_id,
                             uint8_t  cmd,
                             float    pos_deg,
                             float    speed_rpm,
                             float    cur_a,
                             uint8_t* frame) noexcept
{
    if ((frame == nullptr) || !isValidDeviceId(dev_id) || (cmd > kCmdSetRef) ||
        !std::isfinite(pos_deg) || !std::isfinite(speed_rpm) || !std::isfinite(cur_a))
    {
        return 0U;
    }

    initHeader(frame, static_cast<uint32_t>(dev_id));

    const float clamped_pos = clampFloat(pos_deg, -255.0f, 255.0f);
    const float clamped_spd = clampFloat(speed_rpm, -kMaxRpm, kMaxRpm);
    const float clamped_cur = clampFloat(cur_a, -kMaxAmp, kMaxAmp);

    ByteOrder_WriteLE16S(frame + 8U, degToQ7(clamped_pos));
    ByteOrder_WriteLE16S(frame + 10U, rpmToQ15(clamped_spd));
    ByteOrder_WriteLE16S(frame + 12U, ampToQ15(clamped_cur));
    frame[14] = cmd;

    ByteOrder_WriteLE16(frame + 16U, calculateCrc(frame + 4U, 12U));
    return kFrameLen;
}

std::size_t packPositionFrame(uint8_t dev_id, float deg, uint8_t* frame, float speed_rpm) noexcept
{
    return packControlFrame(dev_id, kCmdSetRef, deg, speed_rpm, 0.0f, frame);
}

std::size_t packVelocityFrame(uint8_t dev_id, float rpm, uint8_t* frame) noexcept
{
    if (!std::isfinite(rpm))
    {
        return 0U;
    }
    const float clamped_rpm = clampFloat(rpm, -kMaxRpm, kMaxRpm);
    if ((clamped_rpm != 0.0f) && (rpmToQ15(clamped_rpm) == 0))
    {
        return 0U;
    }
    return packControlFrame(dev_id, kCmdSetRef, 0.0f, clamped_rpm, 0.0f, frame);
}

std::size_t packCommandFrame(uint8_t        dev_id,
                             const Command& cmd,
                             uint8_t*       frame,
                             float          position_speed_rpm) noexcept
{
    switch (cmd.mode)
    {
        case ControlMode::Position:
            return packPositionFrame(dev_id, uradToDeg(cmd.position_urad), frame, position_speed_rpm);
        case ControlMode::Velocity:
            return packVelocityFrame(dev_id, uradsToRpm(cmd.velocity_urad_s), frame);
        case ControlMode::Current:
            return packControlFrame(dev_id, kCmdSetRef, 0.0f, 0.0f, maToAmp(cmd.current_ma), frame);
        default:
            return 0U;
    }
}

std::size_t packStopFrame(uint8_t dev_id, uint8_t* frame) noexcept
{
    return packControlFrame(dev_id, kCmdDisable, 0.0f, 0.0f, 0.0f, frame);
}

} // namespace sdk::motor::detail::gaia_protocol
