/*!
    \file       gaia_device.hpp
    \brief      Gaia 寄存器诊断数据结构与遥测状态模型（内部子模块）
*/
#pragma once

#include "sdk/motor/motor_types.hpp"
#include <cstdint>

namespace sdk::motor {

struct GaiaInfo1 {
    uint16_t vbus_q7{0U};
    int16_t  angle_q7{0};
    uint8_t  temperature{0U}; /*!< 实际温度 = temperature - 50 (°C) */
    uint8_t  soft_ver{0U};
    uint8_t  err_code{0U};
    uint8_t  fsm{0U};
};

struct GaiaInfo2 {
    int16_t angle_q7{0};
    int16_t speed_q15{0};
    int16_t q_cur_q15{0};
    int16_t d_cur_q15{0};
};

struct GaiaInfo3 {
    uint16_t spd_ki_q15{0U};
    uint16_t spd_kp_q12{0U};
    uint16_t pos_kd_q12{0U};
    uint16_t pos_kp_q12{0U};
};

struct GaiaInfo4 {
    uint16_t protect_limit_q15{0U};
    uint16_t max_current_q15{0U};
    uint8_t  param_ver{0U};
    uint8_t  baud_level{0U};
    uint8_t  lpf_level{0U};
};

struct GaiaInfo5 {
    uint16_t recover_delay{0U};
    uint16_t recv_cur_q15{0U};
    uint16_t protect_cur_lv1_q15{0U};
    uint16_t protect_delay_lv1{0U};
};

struct GaiaInfo6 {
    uint16_t spd_limit_q15{0U};
    uint8_t  drv_over_temp{0U};
    uint16_t enc_offset{0U};
    uint8_t  plus_t{0U};
    uint8_t  cold_dt{0U};
};

struct GaiaInfo7 {
    uint8_t sn[8]{};
};

struct GaiaInfo {
    GaiaInfo1 info1{};
    GaiaInfo2 info2{};
    GaiaInfo3 info3{};
    GaiaInfo4 info4{};
    GaiaInfo5 info5{};
    GaiaInfo6 info6{};
    GaiaInfo7 info7{};

    uint32_t info1_count{0U};
    uint32_t info2_count{0U};
    uint32_t info3_count{0U};
    uint32_t info4_count{0U};
    uint32_t info5_count{0U};
    uint32_t info6_count{0U};
    uint32_t info7_count{0U};
    uint32_t info1_ms{0U};
    uint32_t info2_ms{0U};
    uint32_t valid_mask{0U}; /*!< bit0..6 -> Info1..7 */
};

namespace detail {

class GaiaDevice {
public:
    GaiaDevice() = default;

    void reset() noexcept;
    void mergeFrame(uint8_t index, const uint8_t payload[8], uint32_t now_ms) noexcept;
    void checkWatchdog(uint32_t now_ms, uint32_t timeout_ms) noexcept;

    const MotorState& state() const noexcept     { return state_; }
    const GaiaInfo&   info() const noexcept      { return info_; }
    uint8_t           moduleFsm() const noexcept { return module_fsm_; }
    bool              online() const noexcept    { return state_.online; }
    bool              lastRead(uint8_t& index, uint32_t& value) const noexcept
    {
        index = last_reg_index_;
        value = last_reg_value_;
        return has_last_read_;
    }

private:
    MotorState state_{};
    GaiaInfo   info_{};
    uint8_t    module_fsm_{0U};
    uint8_t    last_reg_index_{0U};
    uint32_t   last_reg_value_{0U};
    bool       has_last_read_{false};
};

} // namespace detail
} // namespace sdk::motor
