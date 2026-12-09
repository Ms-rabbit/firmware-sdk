/*!
    \file       rgb_led.hpp
    \brief      三色状态指示灯纯 C++17 多实例驱动
*/
#pragma once

#include "sdk/periph/rgb_led_hw.h"
#include <cstdint>

namespace sdk::periph {

enum class RgbColor : uint8_t {
    Off     = 0U,
    Red     = 1U,
    Green   = 2U,
    Blue    = 3U,
    Yellow  = 4U,
    Magenta = 5U,
    Cyan    = 6U,
    White   = 7U,
};

class RgbLed final {
public:
    explicit RgbLed(const RgbLedHwOps_t& hw_ops, void* hw_ctx = nullptr) noexcept
        : hw_(hw_ops),
          ctx_(hw_ctx)
    {
    }

    ~RgbLed() noexcept = default;

    RgbLed(const RgbLed&)            = delete;
    RgbLed& operator=(const RgbLed&) = delete;
    RgbLed(RgbLed&&)                 = delete;
    RgbLed& operator=(RgbLed&&)      = delete;

    bool     setColor(RgbColor color) noexcept;
    RgbColor currentColor() const noexcept { return color_; }

private:
    const RgbLedHwOps_t& hw_;
    void*                ctx_{nullptr};
    RgbColor             color_{RgbColor::Off};
};

} // namespace sdk::periph
