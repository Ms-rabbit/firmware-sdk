/*!
    \file       rgb_led.cpp
    \brief      三色状态指示灯多实例驱动实现
*/
#include "sdk/periph/rgb_led.hpp"

namespace sdk::periph {

/*! \brief 将语义颜色枚举映射为 R/G/B 三通道开关并写入底层硬件 */
bool RgbLed::setColor(RgbColor color) noexcept {
    if (!RgbLedHw_IsValid(&hw_)) {
        return false;
    }

    bool r = false;
    bool g = false;
    bool b = false;

    switch (color) {
        case RgbColor::Red:
            r = true;
            break;
        case RgbColor::Green:
            g = true;
            break;
        case RgbColor::Blue:
            b = true;
            break;
        case RgbColor::Yellow:
            r = true;
            g = true;
            break;
        case RgbColor::Magenta:
            r = true;
            b = true;
            break;
        case RgbColor::Cyan:
            g = true;
            b = true;
            break;
        case RgbColor::White:
            r = true;
            g = true;
            b = true;
            break;
        case RgbColor::Off:
        default:
            break;
    }

    hw_.set_channels(ctx_, r, g, b);
    color_ = color;
    return true;
}

}  // namespace sdk::periph
