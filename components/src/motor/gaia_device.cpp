/*!
    \file       gaia_device.cpp
    \brief      Gaia 设备状态模型与协议语义解码实现（复用 plat::base 与 gaia_protocol）
*/
#include "sdk/motor/detail/gaia_device.hpp"
#include "plat/base/byte_order.h"
#include "plat/base/time_wrap.hpp"
#include "sdk/motor/detail/gaia_protocol.hpp"
#include <cmath>
#include <cstring>

namespace sdk::motor::detail {

void GaiaDevice::reset() noexcept
{
    state_          = MotorState{};
    info_           = GaiaInfo{};
    module_fsm_     = 0U;
    last_reg_index_ = 0U;
    last_reg_value_ = 0U;
    has_last_read_  = false;
}

void GaiaDevice::mergeFrame(uint8_t index, const uint8_t payload[8], uint32_t now_ms) noexcept
{
    if (payload == nullptr)
    {
        return;
    }

    switch (index)
    {
        case 1U: /* Info1: fsm, err_code, soft_ver, temp, angle_fb(Q7), Vbus(Q7) */
        {
            info_.info1.fsm         = payload[0];
            info_.info1.err_code    = payload[1];
            info_.info1.soft_ver    = payload[2];
            info_.info1.temperature = payload[3];
            info_.info1.angle_q7    = ByteOrder_ReadLE16S(payload + 4U);
            info_.info1.vbus_q7     = ByteOrder_ReadLE16(payload + 6U);
            info_.info1_count++;
            info_.info1_ms          = now_ms;
            info_.valid_mask |= (1U << 0U);

            module_fsm_             = info_.info1.fsm;
            state_.angle_urad       = gaia_protocol::q7ToUrad(info_.info1.angle_q7);
            state_.error_code       = info_.info1.err_code;
            state_.temperature_cdeg =
                static_cast<int16_t>((static_cast<int16_t>(info_.info1.temperature) - 50) * 100);

            const int16_t vbus_q7 = static_cast<int16_t>(info_.info1.vbus_q7);
            state_.voltage_mv     = (vbus_q7 > 0)
                                        ? static_cast<uint16_t>(std::round(gaia_protocol::q7ToFloat(vbus_q7) * 1000.0f))
                                        : 0U;
            break;
        }
        case 2U: /* Info2: D_cur(Q15), Q_cur(Q15), speed(Q15), angle_fb(Q7) */
        {
            info_.info2.d_cur_q15 = ByteOrder_ReadLE16S(payload + 0U);
            info_.info2.q_cur_q15 = ByteOrder_ReadLE16S(payload + 2U);
            info_.info2.speed_q15 = ByteOrder_ReadLE16S(payload + 4U);
            info_.info2.angle_q7  = ByteOrder_ReadLE16S(payload + 6U);
            info_.info2_count++;
            info_.info2_ms        = now_ms;
            info_.valid_mask |= (1U << 1U);

            state_.current_ma      = gaia_protocol::q15ToMa(info_.info2.q_cur_q15);
            state_.velocity_urad_s = gaia_protocol::q15ToUrads(info_.info2.speed_q15);
            state_.angle_urad      = gaia_protocol::q7ToUrad(info_.info2.angle_q7);
            break;
        }
        case 12U: /* Info3 */
        {
            info_.info3.pos_kp_q12 = ByteOrder_ReadLE16(payload + 0U);
            info_.info3.pos_kd_q12 = ByteOrder_ReadLE16(payload + 2U);
            info_.info3.spd_kp_q12 = ByteOrder_ReadLE16(payload + 4U);
            info_.info3.spd_ki_q15 = ByteOrder_ReadLE16(payload + 6U);
            info_.info3_count++;
            info_.valid_mask |= (1U << 2U);
            break;
        }
        case 17U: /* Info4 */
        {
            const uint16_t max_cur  = ByteOrder_ReadLE16(payload + 4U);
            const uint16_t prot_lim = ByteOrder_ReadLE16(payload + 6U);
            if ((payload[0] > 5U) || (payload[1] > 4U) || (payload[3] != 0U) ||
                (max_cur > 32767U) || (prot_lim > 32767U))
            {
                return;
            }
            info_.info4.lpf_level         = payload[0];
            info_.info4.baud_level        = payload[1];
            info_.info4.param_ver         = payload[2];
            info_.info4.max_current_q15   = max_cur;
            info_.info4.protect_limit_q15 = prot_lim;
            info_.info4_count++;
            info_.valid_mask |= (1U << 3U);
            break;
        }
        case 24U: /* Info5 */
        {
            info_.info5.protect_cur_lv1_q15 = ByteOrder_ReadLE16(payload + 0U);
            info_.info5.protect_delay_lv1   = ByteOrder_ReadLE16(payload + 2U);
            info_.info5.recv_cur_q15        = ByteOrder_ReadLE16(payload + 4U);
            info_.info5.recover_delay       = ByteOrder_ReadLE16(payload + 6U);
            info_.info5_count++;
            info_.valid_mask |= (1U << 4U);
            break;
        }
        case 25U: /* Info6 */
        {
            const uint16_t spd_lim = ByteOrder_ReadLE16(payload + 6U);
            if ((payload[5] != 0U) || (spd_lim > 32767U))
            {
                return;
            }
            info_.info6.cold_dt       = payload[0];
            info_.info6.plus_t        = payload[1];
            info_.info6.enc_offset    = ByteOrder_ReadLE16(payload + 2U);
            info_.info6.drv_over_temp = payload[4];
            info_.info6.spd_limit_q15 = spd_lim;
            info_.info6_count++;
            info_.valid_mask |= (1U << 5U);
            break;
        }
        case 32U: /* Info7: 8-byte SN */
        {
            std::memcpy(info_.info7.sn, payload, sizeof(info_.info7.sn));
            info_.info7_count++;
            info_.valid_mask |= (1U << 6U);
            break;
        }
        default:
        {
            last_reg_index_ = index;
            last_reg_value_ = ByteOrder_ReadLE32(payload);
            has_last_read_  = true;
            break;
        }
    }

    state_.online       = true;
    state_.timestamp_ms = now_ms;
}

void GaiaDevice::checkWatchdog(uint32_t now_ms, uint32_t timeout_ms) noexcept
{
    if (state_.online && (plat::base::elapsedSince(now_ms, state_.timestamp_ms) > timeout_ms))
    {
        state_.online = false;
    }
}

} // namespace sdk::motor::detail
