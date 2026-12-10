/*!
    \file       pwm_motor_hw.h
    \brief      通用 PWM + DIR 直流/无刷电机底层硬件操作表契约 (纯 C11 / C++17 通用)
    \details    1. 采用常量函数指针表 (PwmMotorHwOps_t) + 实例上下文 (void *ctx)，零全局单例；
                2. 统一抽象使能/滑行卸力、可选主动刹车、占空比设置与方向引脚控制。
*/
#ifndef SDK_MOTOR_PWM_MOTOR_HW_H
#define SDK_MOTOR_PWM_MOTOR_HW_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*! \brief PWM + DIR 电机底层硬件操作函数表（推荐定义为 const 驻留 Flash .rodata） */
typedef struct {
    /*! \brief 初始化定时器 PWM 与方向 GPIO (可选，NULL 表示已提前初始化) */
    bool (*init)(void *ctx);

    /*! \brief 使能/彻底卸力关断功率输出 (false 时确保 PWM 引脚拉低安全滑行关断) */
    void (*set_enable)(void *ctx, bool enable);

    /*! \brief 设置方向引脚 (true: 正向, false: 反向) */
    void (*set_direction)(void *ctx, bool forward);

    /*! \brief 设置占空比千分比 (0..1000 对应 0.0%..100.0%) */
    void (*set_duty_permille)(void *ctx, uint16_t permille);

    /*! \brief 主动能耗刹车 (可选，NULL 时 stop() 回退为占空比归零 + 关断使能) */
    void (*brake)(void *ctx);
} PwmMotorHwOps_t;

/*! \brief 校验 PWM 电机硬件操作表必填回调是否完备 */
static inline bool PwmMotorHw_IsValid(const PwmMotorHwOps_t *ops) {
    return (ops != NULL) && (ops->set_enable != NULL) && (ops->set_direction != NULL) &&
           (ops->set_duty_permille != NULL);
}

#ifdef __cplusplus
}
#endif

#endif /* SDK_MOTOR_PWM_MOTOR_HW_H */
