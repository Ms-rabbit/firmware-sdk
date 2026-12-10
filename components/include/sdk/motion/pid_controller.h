/**
  ******************************************************************************
  * @file    pid_controller.h
  * @brief   通用带微分低通与任意周期过零处理的 PID 控制器头文件（Layer 2 sdk::motion_algo，纯 C11）
  * @details 零芯片依赖、零堆分配、防首帧微分尖峰、内置空指针校验与全链路防 NaN 保护。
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
    float kp; /*!< 比例增益 */
    float ki; /*!< 积分增益 */
    float kd; /*!< 微分增益 */
    float tau; /*!< 微分一阶低通滤波时间常数 (s) */
    float lim_min; /*!< 输出下限 */
    float lim_max; /*!< 输出上限 */
    float lim_min_int; /*!< 积分项抗饱和下限 */
    float lim_max_int; /*!< 积分项抗饱和上限 */
    float sample_time_s; /*!< 固定控制采样周期 (s，例如 1kHz 为 0.001f) */
    float wrap_period; /*!< 周期归一化跨度 (<=0 表示线性不回绕；360.0f 为角度，2*PI 为弧度) */

    float integrator; /*!< 当前积分累积值 */
    float prev_error; /*!< 上一周期误差值 */
    float differentiator; /*!< 当前滤波后微分项 */
    float prev_measurement; /*!< 上一周期传感器实测值 */
    float out; /*!< 当前限幅后的输出值 */

    bool initialized; /*!< 是否已完成首帧测量同步（防止首帧微分尖峰） */
} Sdk_PidController_t;

/*!
    \brief  初始化/复位 PID 控制器内部状态（清零积分/微分与首帧同步标志）
    \param  pid 控制器实例指针（调用前需填好增益、限幅与采样周期参数）
    \return STATUS_OK 成功；STATUS_ERR_PARAM 空指针
*/
Status_t Sdk_Pid_Init(Sdk_PidController_t *pid);

/*!
    \brief  执行单步 PID 闭环计算（防首帧微分尖峰、支持任意周期过零与防 NaN 保护）
    \param  pid         控制器实例指针
    \param  setpoint    目标设定值
    \param  measurement 当前传感器实测值
    \param  out_cmd     输出限幅后的控制量
    \return STATUS_OK 成功；STATUS_ERR_PARAM 参数非法；STATUS_ERR_RANGE 输入或计算出现 NaN/Inf
*/
Status_t Sdk_Pid_Update(Sdk_PidController_t *pid, float setpoint, float measurement,
                        float *out_cmd);

#ifdef __cplusplus
}
#endif

#endif /* SDK_MOTION_PID_CONTROLLER_H */
