/**
  ******************************************************************************
  * @file    admittance_controller.c
  * @brief   通用二阶导纳柔顺控制器实现（Layer 2 sdk::motion，纯 C11）
  ******************************************************************************
  */

#include "sdk/motion/admittance_controller.h"

#include <math.h>
#include <stddef.h>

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

Status_t Sdk_Admittance_Freeze(Sdk_AdmittanceState_t *state, uint32_t now_ms) {
    if (state == NULL) {
        return STATUS_ERR_PARAM;
    }
    state->v = 0.0f;
    state->a = 0.0f;
    state->last_tick_ms = now_ms;
    return STATUS_OK;
}

Status_t Sdk_Admittance_Step(Sdk_AdmittanceState_t *state,
                             const Sdk_AdmittanceParams_t *params,
                             float f_meas_n,
                             float f_ref_n,
                             uint32_t now_ms,
                             float *out_offset_deg) {
    if (state == NULL || params == NULL || out_offset_deg == NULL) {
        return STATUS_ERR_PARAM;
    }
    if (!isfinite(params->mass_m) || !isfinite(params->damp_b) || !isfinite(params->stiff_k) ||
        !isfinite(params->lpf_alpha) || !isfinite(params->max_vel_deg_s) ||
        !isfinite(params->max_offset_deg) || !isfinite(params->dt_max_s)) {
        return STATUS_ERR_RANGE;
    }
    if (params->mass_m < 0.0f || params->damp_b <= 0.0f || params->stiff_k < 0.0f ||
        params->max_vel_deg_s <= 0.0f || params->max_offset_deg < 0.0f ||
        params->dt_max_s <= 0.0f) {
        return STATUS_ERR_PARAM;
    }

    if (!isfinite(f_meas_n) || !isfinite(f_ref_n)) {
        (void)Sdk_Admittance_Freeze(state, now_ms);
        *out_offset_deg = state->x;
        return STATUS_ERR_RANGE;
    }

    if (!state->initialized) {
        state->last_tick_ms = now_ms;
        state->initialized = true;
        *out_offset_deg = state->x;
        return STATUS_OK;
    }

    const uint32_t dt_ms = (uint32_t)(now_ms - state->last_tick_ms);
    state->last_tick_ms = now_ms;
    float dt_s = (float)dt_ms * 0.001f;
    if (dt_s <= 0.0f) {
        *out_offset_deg = state->x;
        return STATUS_OK;
    }
    if (dt_s > params->dt_max_s) {
        dt_s = params->dt_max_s;
    }

    state->f_filt += params->lpf_alpha * (f_meas_n - state->f_filt);
    float f_err = state->f_filt - f_ref_n;
    if (f_err < 0.0f) {
        f_err = 0.0f;
    }

    if (params->mass_m > 1e-6f) {
        state->a = (f_err - params->damp_b * state->v - params->stiff_k * state->x) / params->mass_m;
        state->v += state->a * dt_s;
    } else {
        state->a = 0.0f;
        state->v = (f_err - params->stiff_k * state->x) / params->damp_b;
    }

    if (!isfinite(state->a) || !isfinite(state->v)) {
        (void)Sdk_Admittance_Freeze(state, now_ms);
        *out_offset_deg = state->x;
        return STATUS_ERR_RANGE;
    }

    if (state->v > params->max_vel_deg_s) {
        state->v = params->max_vel_deg_s;
    } else if (state->v < -params->max_vel_deg_s) {
        state->v = -params->max_vel_deg_s;
    }

    state->x += state->v * dt_s;
    if (!isfinite(state->x)) {
        state->x = 0.0f;
        state->v = 0.0f;
        state->a = 0.0f;
        *out_offset_deg = 0.0f;
        return STATUS_ERR_RANGE;
    }

    if (state->x <= 0.0f) {
        state->x = 0.0f;
        if (state->v < 0.0f) {
            state->v = 0.0f;
        }
    } else if (state->x >= params->max_offset_deg) {
        state->x = params->max_offset_deg;
        if (state->v > 0.0f) {
            state->v = 0.0f;
        }
    }

    *out_offset_deg = state->x;
    return STATUS_OK;
}

Status_t Sdk_Admittance_DecayToZero(Sdk_AdmittanceState_t *state,
                                    float decay_rate_deg_s,
                                    float dt_max_s,
                                    uint32_t now_ms,
                                    float *out_offset_deg) {
    if (state == NULL || out_offset_deg == NULL) {
        return STATUS_ERR_PARAM;
    }
    if (!isfinite(decay_rate_deg_s) || !isfinite(dt_max_s)) {
        return STATUS_ERR_RANGE;
    }
    if (decay_rate_deg_s < 0.0f || dt_max_s <= 0.0f) {
        return STATUS_ERR_PARAM;
    }

    if (!state->initialized) {
        state->last_tick_ms = now_ms;
        state->initialized = true;
        *out_offset_deg = state->x;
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
    if (dt_s > 0.0f && state->x > 0.0f) {
        state->x -= decay_rate_deg_s * dt_s;
        if (state->x < 0.0f) {
            state->x = 0.0f;
        }
    }

    *out_offset_deg = state->x;
    return STATUS_OK;
}
