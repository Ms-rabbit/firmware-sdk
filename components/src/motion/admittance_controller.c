/**
  ******************************************************************************
  * @file    admittance_controller.c
  * @brief   通用二阶导纳柔顺控制器实现（Layer 2 sdk::motion_algo，纯 C11，量纲无关）
  ******************************************************************************
  */

#include "sdk/motion/admittance_controller.h"

#include <math.h>
#include <stddef.h>

/*! \brief 复位二阶导纳状态并同步初始毫秒时间戳 */
Status_t Sdk_Admittance_Reset(Sdk_AdmittanceState_t *state, uint32_t now_ms) {
    if (state == NULL) {
        return STATUS_ERR_PARAM;
    }
    state->x = 0.0f;
    state->v = 0.0f;
    state->a = 0.0f;
    state->f_filt = 0.0f;
    state->last_tick_ms = now_ms;
    state->initialized = true;
    return STATUS_OK;
}

/*! \brief 冻结速度与加速度，保持当前顺应偏移量不突变回弹 */
Status_t Sdk_Admittance_Freeze(Sdk_AdmittanceState_t *state, uint32_t now_ms) {
    if (state == NULL) {
        return STATUS_ERR_PARAM;
    }
    state->v = 0.0f;
    state->a = 0.0f;
    state->last_tick_ms = now_ms;
    return STATUS_OK;
}

/*! \brief 推进二阶导纳动力学方程一步（支持双向/单向限幅与防 NaN 自动冻结） */
Status_t Sdk_Admittance_Step(Sdk_AdmittanceState_t *state, const Sdk_AdmittanceParams_t *params,
                             float f_meas, float f_ref, uint32_t now_ms, float *out_offset) {
    if (state == NULL || params == NULL || out_offset == NULL) {
        return STATUS_ERR_PARAM;
    }
    if (!isfinite(params->mass_m) || !isfinite(params->damp_b) || !isfinite(params->stiff_k) ||
        !isfinite(params->lpf_alpha) || !isfinite(params->max_vel) ||
        !isfinite(params->min_offset) || !isfinite(params->max_offset) ||
        !isfinite(params->dt_max_s)) {
        return STATUS_ERR_RANGE;
    }
    if (params->mass_m < 0.0f || params->damp_b <= 0.0f || params->stiff_k < 0.0f ||
        params->max_vel <= 0.0f || params->min_offset > params->max_offset ||
        params->dt_max_s <= 0.0f) {
        return STATUS_ERR_PARAM;
    }

    if (!isfinite(f_meas) || !isfinite(f_ref)) {
        (void)Sdk_Admittance_Freeze(state, now_ms);
        *out_offset = state->x;
        return STATUS_ERR_RANGE;
    }

    if (!state->initialized) {
        state->last_tick_ms = now_ms;
        state->initialized = true;
        *out_offset = state->x;
        return STATUS_OK;
    }

    const uint32_t dt_ms = (uint32_t)(now_ms - state->last_tick_ms);
    state->last_tick_ms = now_ms;
    float dt_s = (float)dt_ms * 0.001f;
    if (dt_s <= 0.0f) {
        *out_offset = state->x;
        return STATUS_OK;
    }
    if (dt_s > params->dt_max_s) {
        dt_s = params->dt_max_s;
    }

    state->f_filt += params->lpf_alpha * (f_meas - state->f_filt);
    float f_err = state->f_filt - f_ref;
    if (params->unilateral_positive_only && (f_err < 0.0f)) {
        f_err = 0.0f;
    }

    if (params->mass_m > 1e-6f) {
        state->a =
            (f_err - params->damp_b * state->v - params->stiff_k * state->x) / params->mass_m;
        state->v += state->a * dt_s;
    } else {
        state->a = 0.0f;
        state->v = (f_err - params->stiff_k * state->x) / params->damp_b;
    }

    if (!isfinite(state->a) || !isfinite(state->v)) {
        (void)Sdk_Admittance_Freeze(state, now_ms);
        *out_offset = state->x;
        return STATUS_ERR_RANGE;
    }

    if (state->v > params->max_vel) {
        state->v = params->max_vel;
    } else if (state->v < -params->max_vel) {
        state->v = -params->max_vel;
    }

    state->x += state->v * dt_s;
    if (!isfinite(state->x)) {
        state->x = 0.0f;
        state->v = 0.0f;
        state->a = 0.0f;
        *out_offset = 0.0f;
        return STATUS_ERR_RANGE;
    }

    if (state->x <= params->min_offset) {
        state->x = params->min_offset;
        if (state->v < 0.0f) {
            state->v = 0.0f;
        }
    } else if (state->x >= params->max_offset) {
        state->x = params->max_offset;
        if (state->v > 0.0f) {
            state->v = 0.0f;
        }
    }

    *out_offset = state->x;
    return STATUS_OK;
}

/*! \brief 将正/负顺应偏移量按恒定斜率平滑衰减回零 */
Status_t Sdk_Admittance_DecayToZero(Sdk_AdmittanceState_t *state, float decay_rate, float dt_max_s,
                                    uint32_t now_ms, float *out_offset) {
    if (state == NULL || out_offset == NULL) {
        return STATUS_ERR_PARAM;
    }
    if (!isfinite(decay_rate) || !isfinite(dt_max_s)) {
        return STATUS_ERR_RANGE;
    }
    if (decay_rate < 0.0f || dt_max_s <= 0.0f) {
        return STATUS_ERR_PARAM;
    }

    if (!state->initialized) {
        state->last_tick_ms = now_ms;
        state->initialized = true;
        *out_offset = state->x;
        return STATUS_OK;
    }

    const uint32_t dt_ms = (uint32_t)(now_ms - state->last_tick_ms);
    state->last_tick_ms = now_ms;
    float dt_s = (float)dt_ms * 0.001f;
    if (dt_s > dt_max_s) {
        dt_s = dt_max_s;
    }

    state->v = 0.0f;
    state->a = 0.0f;
    if (dt_s > 0.0f) {
        const float step = decay_rate * dt_s;
        if (state->x > 0.0f) {
            state->x = (state->x > step) ? (state->x - step) : 0.0f;
        } else if (state->x < 0.0f) {
            state->x = (state->x < -step) ? (state->x + step) : 0.0f;
        }
    }

    *out_offset = state->x;
    return STATUS_OK;
}
