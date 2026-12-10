/*!
    \file       rgb_led_hw.h
    \brief      三色状态 RGB LED 底层 GPIO 硬件操作表契约 (纯 C11 / C++17 通用)
*/
#ifndef SDK_PERIPH_RGB_LED_HW_H
#define SDK_PERIPH_RGB_LED_HW_H

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /*! \brief 设置 R/G/B 三个通道的亮灭状态 (true: 点亮, false: 熄灭) */
    void (*set_channels)(void *ctx, bool r_on, bool g_on, bool b_on);
} RgbLedHwOps_t;

/*! \brief 校验 RGB LED 硬件操作表必填回调是否完备 */
static inline bool RgbLedHw_IsValid(const RgbLedHwOps_t *ops) {
    return (ops != NULL) && (ops->set_channels != NULL);
}

#ifdef __cplusplus
}
#endif

#endif /* SDK_PERIPH_RGB_LED_HW_H */
