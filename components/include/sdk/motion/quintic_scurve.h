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

Status_t Sdk_Scurve_Plan(Sdk_QuinticScurve_t *sc, float start_pos, float target_pos, float max_vel,
                         float max_acc);

Status_t Sdk_Scurve_Step(Sdk_QuinticScurve_t *sc, float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* SDK_MOTION_QUINTIC_SCURVE_H */
