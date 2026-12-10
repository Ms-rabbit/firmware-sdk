/**
  ******************************************************************************
  * @file    quintic_scurve.c
  * @brief   五次多项式 S 型轨迹规划器实现（Layer 2 sdk::motion，纯 C11）
  ******************************************************************************
  */

#include "sdk/motion/quintic_scurve.h"

#include <math.h>
#include <stddef.h>

Status_t Sdk_Scurve_Plan(Sdk_QuinticScurve_t *sc,
                         float start_pos,
                         float target_pos,
                         float max_vel_deg_s,
                         float max_acc_deg_s2) {
    if (sc == NULL) {
        return STATUS_ERR_PARAM;
    }
    if (!isfinite(start_pos) || !isfinite(target_pos) || !isfinite(max_vel_deg_s) ||
        !isfinite(max_acc_deg_s2)) {
        return STATUS_ERR_RANGE;
    }
    if (max_vel_deg_s <= 0.0f || max_acc_deg_s2 <= 0.0f) {
        return STATUS_ERR_PARAM;
    }

    const float delta = target_pos - start_pos;
    const float abs_delta = fabsf(delta);
    sc->start_pos = start_pos;
    sc->target_pos = target_pos;
    sc->delta_pos = delta;
    sc->elapsed_time_s = 0.0f;
    sc->current_ref_pos = start_pos;
    sc->current_ref_vel = 0.0f;

    if (abs_delta < 1e-4f) {
        sc->total_time_s = 0.0f;
        sc->is_planning = false;
        sc->current_ref_pos = target_pos;
        return STATUS_OK;
    }

    /* 五次多项式峰值速度 v_peak = 1.875 * |D| / T，峰值加速度 a_peak = 5.7735 * |D| / T^2 */
    const float t_vel = (1.875f * abs_delta) / max_vel_deg_s;
    const float t_acc = sqrtf((5.7735f * abs_delta) / max_acc_deg_s2);
    float total_t = (t_vel > t_acc) ? t_vel : t_acc;
    if (total_t < 0.01f) {
        total_t = 0.01f;
    }

    sc->total_time_s = total_t;
    sc->is_planning = true;
    return STATUS_OK;
}

Status_t Sdk_Scurve_Step(Sdk_QuinticScurve_t *sc, float dt_s) {
    if (sc == NULL) {
        return STATUS_ERR_PARAM;
    }
    if (!isfinite(dt_s)) {
        return STATUS_ERR_RANGE;
    }
    if (dt_s < 0.0f) {
        return STATUS_ERR_PARAM;
    }
    if (!sc->is_planning || sc->total_time_s <= 0.0f) {
        sc->current_ref_pos = sc->target_pos;
        sc->current_ref_vel = 0.0f;
        sc->is_planning = false;
        return STATUS_OK;
    }

    sc->elapsed_time_s += dt_s;
    if (sc->elapsed_time_s >= sc->total_time_s) {
        sc->elapsed_time_s = sc->total_time_s;
        sc->current_ref_pos = sc->target_pos;
        sc->current_ref_vel = 0.0f;
        sc->is_planning = false;
        return STATUS_OK;
    }

    const float u = sc->elapsed_time_s / sc->total_time_s;
    const float u2 = u * u;
    const float u3 = u2 * u;
    const float u4 = u3 * u;
    const float u5 = u4 * u;

    const float s = 10.0f * u3 - 15.0f * u4 + 6.0f * u5;
    const float ds_du = 30.0f * u2 - 60.0f * u3 + 30.0f * u4;

    sc->current_ref_pos = sc->start_pos + sc->delta_pos * s;
    sc->current_ref_vel = (sc->delta_pos * ds_du) / sc->total_time_s;
    return STATUS_OK;
}
