/**
  ******************************************************************************
  * @file    quintic_scurve.c
  * @brief   五次多项式 S 型轨迹规划器实现（Layer 2 sdk::motion_algo，纯 C11，量纲无关）
  ******************************************************************************
  */

#include "sdk/motion/quintic_scurve.h"

#include <math.h>
#include <stddef.h>

/*! \brief 规划 C2 连续五次多项式 S 型轨迹，按最大速度与最大加速度约束计算总时长 */
Status_t Sdk_Scurve_Plan(Sdk_QuinticScurve_t *sc, float start_pos, float target_pos, float max_vel,
                         float max_acc) {
    if (sc == NULL) {
        return STATUS_ERR_PARAM;
    }
    if (!isfinite(start_pos) || !isfinite(target_pos) || !isfinite(max_vel) || !isfinite(max_acc)) {
        sc->is_planning = false;
        sc->current_ref_vel = 0.0f;
        return STATUS_ERR_RANGE;
    }

    sc->start_pos = start_pos;
    sc->target_pos = target_pos;
    sc->delta_pos = target_pos - start_pos;
    sc->elapsed_time_s = 0.0f;
    sc->current_ref_pos = start_pos;
    sc->current_ref_vel = 0.0f;

    const float dist = fabsf(sc->delta_pos);
    if (dist < 1e-4f) {
        sc->total_time_s = 0.0f;
        sc->is_planning = false;
        sc->current_ref_pos = target_pos;
        return STATUS_OK;
    }

    if (max_vel <= 0.0f || max_acc <= 0.0f) {
        sc->total_time_s = 0.0f;
        sc->is_planning = false;
        return STATUS_ERR_PARAM;
    }

    /* 五次多项式最大速度系数 1.875，最大加速度系数 5.7735 */
    const float t_v = 1.875f * dist / max_vel;
    const float t_a = sqrtf(5.7735f * dist / max_acc);
    sc->total_time_s = (t_v > t_a) ? t_v : t_a;
    if (sc->total_time_s < 0.01f) {
        sc->total_time_s = 0.01f;
    }

    sc->is_planning = true;
    return STATUS_OK;
}

/*! \brief 推进 S 曲线一个时间步，更新参考位置与前馈速度 */
Status_t Sdk_Scurve_Step(Sdk_QuinticScurve_t *sc, float dt_s) {
    if (sc == NULL) {
        return STATUS_ERR_PARAM;
    }
    if (!isfinite(dt_s)) {
        sc->current_ref_vel = 0.0f;
        return STATUS_ERR_RANGE;
    }
    if (dt_s < 0.0f) {
        sc->current_ref_vel = 0.0f;
        return STATUS_ERR_PARAM;
    }
    if (!sc->is_planning) {
        sc->current_ref_vel = 0.0f;
        return STATUS_OK;
    }

    sc->elapsed_time_s += dt_s;
    if (sc->elapsed_time_s >= sc->total_time_s || sc->total_time_s <= 0.0f) {
        sc->elapsed_time_s = sc->total_time_s;
        sc->current_ref_pos = sc->target_pos;
        sc->current_ref_vel = 0.0f;
        sc->is_planning = false;
        return STATUS_OK;
    }

    const float tau = sc->elapsed_time_s / sc->total_time_s;
    const float tau2 = tau * tau;
    const float tau3 = tau2 * tau;
    const float tau4 = tau3 * tau;
    const float tau5 = tau4 * tau;

    const float s = 10.0f * tau3 - 15.0f * tau4 + 6.0f * tau5;
    const float ds_dtau = 30.0f * tau2 - 60.0f * tau3 + 30.0f * tau4;

    const float ref_pos = sc->start_pos + sc->delta_pos * s;
    const float ref_vel = (sc->delta_pos / sc->total_time_s) * ds_dtau;
    if (!isfinite(ref_pos) || !isfinite(ref_vel)) {
        sc->current_ref_vel = 0.0f;
        sc->is_planning = false;
        return STATUS_ERR_RANGE;
    }

    sc->current_ref_pos = ref_pos;
    sc->current_ref_vel = ref_vel;
    return STATUS_OK;
}
