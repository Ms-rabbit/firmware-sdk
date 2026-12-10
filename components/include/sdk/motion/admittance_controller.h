/**
  ******************************************************************************
  * @file    admittance_controller.h
  * @brief   通用二阶导纳柔顺控制器头文件（Layer 2 sdk::motion，纯 C11）
  * @details 求解 M*a + B*v + K*x = f_filt - f_ref，支持一阶退化模型（M == 0）、
  *          uint32_t 49.7 天无符号防回绕、防 NaN 自动冻结与单向退让限幅。
  ******************************************************************************
  */
#ifndef SDK_MOTION_ADMITTANCE_CONTROLLER_H
#define SDK_MOTION_ADMITTANCE_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include "plat/base/status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float mass_m;         /*!< 虚拟质量 M (N·s^2/deg；<= 1e-6f 时退化为一阶模型) */
    float damp_b;         /*!< 虚拟阻尼 B (N·s/deg，须 > 0) */
    float stiff_k;        /*!< 虚拟刚度 K (N/deg，须 >= 0) */
    float lpf_alpha;      /*!< 测力一阶低通滤波系数 (0..1) */
    float max_vel_deg_s;  /*!< 最大退让速度限幅 (deg/s，须 > 0) */
    float max_offset_deg; /*!< 最大顺应退让角限幅 (deg，须 >= 0) */
    float dt_max_s;       /*!< 单步积分最大步长上限 (s，须 > 0) */
} Sdk_AdmittanceParams_t;

typedef struct {
    float x;               /*!< 当前顺应退让角偏移量 (deg >= 0) */
    float v;               /*!< 当前退让速度 (deg/s) */
    float a;               /*!< 当前退让加速度 (deg/s^2) */
    float f_filt;          /*!< 一阶低通滤波后的测力 (N) */
    uint32_t last_tick_ms; /*!< 上一次步进的系统毫秒时间戳 */
    bool initialized;      /*!< 是否已完成首帧时间戳初始化 */
} Sdk_AdmittanceState_t;

Status_t Sdk_Admittance_Reset(Sdk_AdmittanceState_t *state, uint32_t now_ms);

Status_t Sdk_Admittance_Freeze(Sdk_AdmittanceState_t *state, uint32_t now_ms);

Status_t Sdk_Admittance_Step(Sdk_AdmittanceState_t *state,
                             const Sdk_AdmittanceParams_t *params,
                             float f_meas_n,
                             float f_ref_n,
                             uint32_t now_ms,
                             float *out_offset_deg);

Status_t Sdk_Admittance_DecayToZero(Sdk_AdmittanceState_t *state,
                                    float decay_rate_deg_s,
                                    float dt_max_s,
                                    uint32_t now_ms,
                                    float *out_offset_deg);

#ifdef __cplusplus
}
#endif

#endif /* SDK_MOTION_ADMITTANCE_CONTROLLER_H */
