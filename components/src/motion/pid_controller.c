/**
  ******************************************************************************
  * @file    pid_controller.c
  * @brief   通用单精度 PID 控制器实现（Layer 2 sdk::motion_algo，纯 C11）
  * @details 采用测量值微分（Derivative-on-Measurement）与一阶低通滤波，
  *          支持首帧无微分尖峰启动、任意周期 fmodf 过零最短路径解算与全链路防 NaN 保护。
  ******************************************************************************
  */

#include "sdk/motion/pid_controller.h"

#include <math.h>
#include <stddef.h>

/*! \brief 按给定周期将差值归一化到 [-period/2, +period/2)（period <= 0 时原样返回） */
static float pid_wrapDelta(float delta, float period) {
    if (period <= 0.0f) {
        return delta;
    }
    const float half = 0.5f * period;
    float wrapped = fmodf(delta + half, period);
    if (wrapped < 0.0f) {
        wrapped += period;
    }
    return wrapped - half;
}

/*! \brief 复位 PID 内部积分/微分与首帧同步标志 */
Status_t Sdk_Pid_Init(Sdk_PidController_t *pid) {
    if (pid == NULL) {
        return STATUS_ERR_PARAM;
    }

    pid->integrator = 0.0f;
    pid->prev_error = 0.0f;
    pid->differentiator = 0.0f;
    pid->prev_measurement = 0.0f;
    pid->out = 0.0f;
    pid->initialized = false;
    return STATUS_OK;
}

/*! \brief 执行单步带首帧防微分尖峰、任意周期过零与防 NaN 保护的 PID 计算 */
Status_t Sdk_Pid_Update(Sdk_PidController_t *pid, float setpoint, float measurement,
                        float *out_cmd) {
    if (pid == NULL || out_cmd == NULL) {
        return STATUS_ERR_PARAM;
    }
    if (!isfinite(setpoint) || !isfinite(measurement)) {
        pid->out = 0.0f;
        *out_cmd = 0.0f;
        return STATUS_ERR_RANGE;
    }
    if (!isfinite(pid->sample_time_s) || pid->sample_time_s <= 0.0f ||
        !isfinite(pid->wrap_period)) {
        pid->out = 0.0f;
        *out_cmd = 0.0f;
        return STATUS_ERR_PARAM;
    }

    const float error = pid_wrapDelta(setpoint - measurement, pid->wrap_period);
    const float proportional = pid->kp * error;

    const float prev_err = pid->initialized ? pid->prev_error : error;
    pid->integrator = pid->integrator + 0.5f * pid->ki * pid->sample_time_s * (error + prev_err);
    if (pid->integrator > pid->lim_max_int) {
        pid->integrator = pid->lim_max_int;
    } else if (pid->integrator < pid->lim_min_int) {
        pid->integrator = pid->lim_min_int;
    }

    const float denom = 2.0f * pid->tau + pid->sample_time_s;
    if (!isfinite(denom) || denom <= 0.0f) {
        pid->out = 0.0f;
        *out_cmd = 0.0f;
        return STATUS_ERR_PARAM;
    }

    /* 首帧同步 prev_measurement，消除非零初值导致的微分尖峰 (Derivative Kick) */
    if (!pid->initialized) {
        pid->differentiator = 0.0f;
        pid->initialized = true;
    } else {
        const float diff_meas =
            pid_wrapDelta(measurement - pid->prev_measurement, pid->wrap_period);
        pid->differentiator = -(2.0f * pid->kd * diff_meas +
                                (2.0f * pid->tau - pid->sample_time_s) * pid->differentiator) /
                              denom;
    }

    float output = proportional + pid->integrator + pid->differentiator;
    if (!isfinite(output)) {
        pid->out = 0.0f;
        *out_cmd = 0.0f;
        return STATUS_ERR_RANGE;
    }

    if (output > pid->lim_max) {
        output = pid->lim_max;
    } else if (output < pid->lim_min) {
        output = pid->lim_min;
    }

    pid->out = output;
    pid->prev_error = error;
    pid->prev_measurement = measurement;
    *out_cmd = output;
    return STATUS_OK;
}
