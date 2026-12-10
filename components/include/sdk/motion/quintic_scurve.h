/**
  ******************************************************************************
  * @file    quintic_scurve.h
  * @brief   五次多项式 S 型轨迹规划器头文件（Layer 2 sdk::motion_algo，纯 C11，量纲无关）
  * @details 保证起止位置、速度、加速度连续（C2 连续），零芯片依赖与零堆分配；
  *          位置/速度/加速度采用统一调用方物理单位（如 urad、rad、deg 或 mm）。
  ******************************************************************************
  */
#ifndef SDK_MOTION_QUINTIC_SCURVE_H
#define SDK_MOTION_QUINTIC_SCURVE_H

#include <stdbool.h>

#include "plat/base/status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float start_pos; /*!< 轨迹起点位置 (调用方统一单位) */
    float target_pos; /*!< 轨迹目标位置 (调用方统一单位) */
    float delta_pos; /*!< 总位移量 target_pos - start_pos */
    float total_time_s; /*!< 规划总时长 (s) */
    float elapsed_time_s; /*!< 当前已执行时间 (s) */
    bool is_planning; /*!< 是否正在规划执行中 */
    float current_ref_pos; /*!< 当前周期插补参考位置 */
    float current_ref_vel; /*!< 当前周期插补参考速度前馈 (单位/s) */
} Sdk_QuinticScurve_t;

/*!
    \brief  规划一条 C2 连续的五次多项式 S 型轨迹（量纲无关）
    \param  sc         规划器实例指针
    \param  start_pos  起点位置
    \param  target_pos 目标位置
    \param  max_vel    允许的最大速度幅值（单位/s，须 > 0）
    \param  max_acc    允许的最大加速度幅值（单位/s^2，须 > 0）
    \return STATUS_OK 成功；STATUS_ERR_PARAM 参数非法；STATUS_ERR_RANGE 含 NaN/Inf
*/
Status_t Sdk_Scurve_Plan(Sdk_QuinticScurve_t *sc, float start_pos, float target_pos, float max_vel,
                         float max_acc);

/*!
    \brief  推进五次 S 曲线插补一个时间步，更新 current_ref_pos 与 current_ref_vel
    \param  sc   规划器实例指针
    \param  dt_s 控制周期步长（s，须 >= 0）
    \return STATUS_OK 成功；STATUS_ERR_PARAM 指针为空或 dt_s < 0；STATUS_ERR_RANGE 出现 NaN/Inf
*/
Status_t Sdk_Scurve_Step(Sdk_QuinticScurve_t *sc, float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* SDK_MOTION_QUINTIC_SCURVE_H */
