/**
  ******************************************************************************
  * @file    pid_controller.c
  * @brief   通用单精度 PID 控制器实现（Layer 2 sdk::motion，纯 C11）
  * @details 采用测量值微分（Derivative-on-Measurement）与带通低通滤波，
  *          支持抗积分饱和、360° 角度过零最短路径解算与全链路防 NaN 保护。
  ******************************************************************************
  */

#include "sdk/motion/pid_controller.h"

#include <math.h>
#include <stddef.h>

Status_t Sdk_Pid_Init(Sdk_PidController_t *pid) {
    if (pid == NULL) {
        return STATUS_ERR_PARAM;
    }

    pid->integrator = 0.0f;
    pid->prev_error = 0.0f;
    pid->differentiator = 0.0f;
    pid->prev_measurement = 0.0f;
    pid->out = 0.0f;
    return STATUS_OK;
}

Status_t Sdk_Pid_Update(Sdk_PidController_t *pid,
                        float setpoint,
                        float measurement,
                        float *out_cmd) {
    if (pid == NULL || out_cmd == NULL) {
        return STATUS_ERR_PARAM;
    }
    if (!isfinite(setpoint) || !isfinite(measurement)) {
        pid->out = 0.0f;
        *out_cmd = 0.0f;
        return STATUS_ERR_RANGE;
    }
    if (!isfinite(pid->sample_time_s) || pid->sample_time_s <= 0.0f) {
        pid->out = 0.0f;
        *out_cmd = 0.0f;
        return STATUS_ERR_PARAM;
    }

    float error = setpoint - measurement;
    if (pid->is_angle) {
        if (error > 180.0f) {
            error -= 360.0f;
        } else if (error < -180.0f) {
            error += 360.0f;
        }
    }

    const float proportional = pid->kp * error;

    pid->integrator =
        pid->integrator + 0.5f * pid->ki * pid->sample_time_s * (error + pid->prev_error);
    if (pid->integrator > pid->lim_max_int) {
        pid->integrator = pid->lim_max_int;
    } else if (pid->integrator < pid->lim_min_int) {
        pid->integrator = pid->lim_min_int;
    }

    float diff_meas = measurement - pid->prev_measurement;
    if (pid->is_angle) {
        if (diff_meas > 180.0f) {
            diff_meas -= 360.0f;
        } else if (diff_meas < -180.0f) {
            diff_meas += 360.0f;
        }
    }

    const float denom = 2.0f * pid->tau + pid->sample_time_s;
    if (!isfinite(denom) || denom <= 0.0f) {
        pid->out = 0.0f;
        *out_cmd = 0.0f;
        return STATUS_ERR_PARAM;
    }

    pid->differentiator =
        -(2.0f * pid->kd * diff_meas + (2.0f * pid->tau - pid->sample_time_s) * pid->differentiator) /
        denom;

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
