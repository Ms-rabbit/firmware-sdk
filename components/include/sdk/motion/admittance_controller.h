/**
  ******************************************************************************
  * @file    admittance_controller.h
  * @brief   通用二阶导纳柔顺控制器头文件（Layer 2 sdk::motion_algo，纯 C11，量纲无关）
  * @details 求解 M*a + B*v + K*x = f_filt - f_ref，支持双向/单向可配柔顺退让、
  *          一阶退化模型（M == 0）、uint32_t 无符号防回绕与防 NaN 自动冻结。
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
    float mass_m; /*!< 虚拟质量 M (F·s^2/unit；<= 1e-6f 时退化为一阶模型) */
    float damp_b; /*!< 虚拟阻尼 B (F·s/unit，须 > 0) */
    float stiff_k; /*!< 虚拟刚度 K (F/unit，须 >= 0) */
    float lpf_alpha; /*!< 测力一阶低通滤波系数 (0..1) */
    float max_vel; /*!< 最大顺应速度限幅 (unit/s，须 > 0) */
    float min_offset; /*!< 顺应偏移下限 (unit，须 <= max_offset) */
    float max_offset; /*!< 顺应偏移上限 (unit，须 >= min_offset) */
    float dt_max_s; /*!< 单步积分最大步长上限 (s，须 > 0) */
    bool
        unilateral_positive_only; /*!< true: 仅响应正向过载力 (f_err < 0 截断为 0)；false: 双向柔顺 */
} Sdk_AdmittanceParams_t;

typedef struct {
    float x; /*!< 当前顺应偏移量 (unit) */
    float v; /*!< 当前顺应速度 (unit/s) */
    float a; /*!< 当前顺应加速度 (unit/s^2) */
    float f_filt; /*!< 一阶低通滤波后的测力 */
    uint32_t last_tick_ms; /*!< 上一次步进的系统毫秒时间戳 */
    bool initialized; /*!< 是否已完成首帧时间戳初始化 */
} Sdk_AdmittanceState_t;

/*!
    \brief  复位导纳控制器状态（清零位移/速度/加速度/滤波力并同步毫秒时间戳）
    \param  state  状态结构体指针
    \param  now_ms 当前系统毫秒时间戳
    \return STATUS_OK 成功；STATUS_ERR_PARAM 空指针
*/
Status_t Sdk_Admittance_Reset(Sdk_AdmittanceState_t *state, uint32_t now_ms);

/*!
    \brief  冻结导纳控制器速度与加速度（保持当前顺应偏移量 x 不突变回弹）
    \param  state  状态结构体指针
    \param  now_ms 当前系统毫秒时间戳
    \return STATUS_OK 成功；STATUS_ERR_PARAM 空指针
*/
Status_t Sdk_Admittance_Freeze(Sdk_AdmittanceState_t *state, uint32_t now_ms);

/*!
    \brief  推进二阶导纳方程一步（支持双向/单向限幅、一阶退化、时间戳防回绕与防 NaN 冻结）
    \param  state      状态结构体指针
    \param  params     虚拟质量/阻尼/刚度与限幅参数指针
    \param  f_meas     当前外力测量值
    \param  f_ref      期望参考力
    \param  now_ms     当前系统毫秒时间戳
    \param  out_offset 输出当前限幅后的顺应偏移量
    \return STATUS_OK 成功；STATUS_ERR_PARAM 参数非法；STATUS_ERR_RANGE 输入或解算出现 NaN/Inf
*/
Status_t Sdk_Admittance_Step(Sdk_AdmittanceState_t *state, const Sdk_AdmittanceParams_t *params,
                             float f_meas, float f_ref, uint32_t now_ms, float *out_offset);

/*!
    \brief  按恒定斜率将当前顺应偏移量（正/负双向）平滑衰减回零
    \param  state      状态结构体指针
    \param  decay_rate 衰减速率幅值（unit/s，须 >= 0）
    \param  dt_max_s   单步最大步长上限（s，须 > 0）
    \param  now_ms     当前系统毫秒时间戳
    \param  out_offset 输出衰减后的顺应偏移量
    \return STATUS_OK 成功；STATUS_ERR_PARAM 参数非法；STATUS_ERR_RANGE 出现 NaN/Inf
*/
Status_t Sdk_Admittance_DecayToZero(Sdk_AdmittanceState_t *state, float decay_rate, float dt_max_s,
                                    uint32_t now_ms, float *out_offset);

#ifdef __cplusplus
}
#endif

#endif /* SDK_MOTION_ADMITTANCE_CONTROLLER_H */
