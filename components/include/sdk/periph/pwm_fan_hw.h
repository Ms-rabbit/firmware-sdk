/*!
    \file       pwm_fan_hw.h
    \brief      PWM 散热风扇/水泵底层硬件操作表契约 (纯 C11 / C++17 通用)
*/
#ifndef SDK_PERIPH_PWM_FAN_HW_H
#define SDK_PERIPH_PWM_FAN_HW_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /*! \brief 初始化风扇 PWM 定时器通道 (可选，NULL 表示已提前初始化) */
    bool (*init)(void *ctx);

    /*! \brief 设置风扇占空比千分比 (0..1000) */
    void (*set_duty_permille)(void *ctx, uint16_t permille);
} PwmFanHwOps_t;

/*! \brief 校验 PWM 风扇硬件操作表必填回调是否完备 */
static inline bool PwmFanHw_IsValid(const PwmFanHwOps_t *ops) {
    return (ops != NULL) && (ops->set_duty_permille != NULL);
}

#ifdef __cplusplus
}
#endif

#endif /* SDK_PERIPH_PWM_FAN_HW_H */
