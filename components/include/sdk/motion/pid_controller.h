/**
  ******************************************************************************
  * @file    pid_controller.h
  * @brief   通用带微分低通与角度过零处理的 PID 控制器头文件（Layer 2 sdk::motion，纯 C11）
  * @details 零芯片依赖、零堆分配、内置空指针校验与全链路防 NaN 保护，供全产品线复用。
  ******************************************************************************
  */
#ifndef SDK_MOTION_PID_CONTROLLER_H
#define SDK_MOTION_PID_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include "plat/base/status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float kp;               /*!< 比例增益 */
    float ki;               /*!< 积分增益 */
    float kd;               /*!< 微分增益 */
    float tau;              /*!< 微分一阶低通滤波时间常数 (s) */
    float lim_min;          /*!< 输出下限 */
    float lim_max;          /*!< 输出上限 */
    float lim_min_int;      /*!< 积分项抗饱和下限 */
    float lim_max_int;      /*!< 积分项抗饱和上限 */
    float sample_time_s;    /*!< 固定控制采样周期 (s，例如 1kHz 为 0.001f) */

    float integrator;       /*!< 当前积分累积值 */
    float prev_error;       /*!< 上一周期误差值 */
    float differentiator;   /*!< 当前滤波后微分项 */
    float prev_measurement; /*!< 上一周期传感器实测值 */
    float out;              /*!< 当前限幅后的输出值 */

    bool is_angle;          /*!< 是否启用 360° 角度圆周过零最短路径处理 */
} Sdk_PidController_t;

Status_t Sdk_Pid_Init(Sdk_PidController_t *pid);

Status_t Sdk_Pid_Update(Sdk_PidController_t *pid,
                        float setpoint,
                        float measurement,
                        float *out_cmd);

#ifdef __cplusplus
}
#endif

#endif /* SDK_MOTION_PID_CONTROLLER_H */
