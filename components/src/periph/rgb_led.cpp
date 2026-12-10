#include "sdk/periph/rgb_led.hpp"

namespace sdk::periph {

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
