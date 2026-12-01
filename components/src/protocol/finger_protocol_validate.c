/*!
    \file       finger_protocol_validate.c
    \brief      灵巧手 CAN-FD V2.0 协议栈 - 载荷静态合规校验 (纯 C11)
*/
#include "finger_protocol_internal.h"
#include "plat/base/byte_order.h"
#include <stdbool.h>

/* =========================================================================
 * 1. 协议位域与范围具名常量
 * ========================================================================= */

#define FP_FAULT_BITS_MASK           UINT32_C(0x000000FF)
#define FP_CAPABILITIES_MASK         UINT32_C(0x000001FF)
#define FP_SAMPLE_AGE_UNKNOWN        UINT32_C(0xFFFFFFFF)
#define FP_F32_EXP_MASK              UINT32_C(0x7F800000)

#define FP_STOP_CODE_LATCH           (1U)
#define FP_STOP_REASON_MIN           (1U)
#define FP_STOP_REASON_MAX           (3U)
#define FP_HEALTH_MAX                (2U)
#define FP_PROGRESS_PERMILLE_MAX     (1000U)

#define FP_SETPOINT_POS_VALIDITY_MAX (500U)
#define FP_SETPOINT_DYN_VALIDITY_MAX (20U)

#define FP_MFB_VALID_MEAS_MASK       (0x001FU) /*!< bit0..4: pos/vel/cur/trq/temp */
#define FP_MFB_VALID_TEMP_BIT        (0x0010U)
#define FP_MFB_VALID_TIME_BIT        (0x0020U)
#define FP_MFB_VALID_SEQ_BIT         (0x0040U)
#define FP_MFB_VALID_RESERVED_MASK   (0xFF00U)

#define FP_ANGLE_VALID_RAW_BIT       (0x01U)
#define FP_ANGLE_VALID_CALIB_BIT     (0x02U)
#define FP_ANGLE_VALID_ALL_MASK      (0x03U)

#define FP_STRAIN_VALID_CALIB_BIT    (0x04U)
#define FP_STRAIN_VALID_TEMP_BIT     (0x08U)
#define FP_STRAIN_VALID_DATA_MASK    (0x07U)
#define FP_STRAIN_VALID_ALL_MASK     (0x0FU)
#define FP_STRAIN_STATUS_FAULT_MASK  (0x0003U)
#define FP_STRAIN_STATUS_UNCAL_BIT   (0x0004U)
#define FP_STRAIN_STATUS_ALL_MASK    (0x0007U)

#define FP_TACTILE_FLAGS_LAST_BIT    (0x01U)

/* =========================================================================
 * 2. 内部辅助校验函数
 * ========================================================================= */

static bool fpIsZeroBytes(const uint8_t *p, unsigned int n)
{
    for (unsigned int i = 0U; i < n; ++i)
    {
        if (p[i] != 0U)
        {
            return false;
        }
    }
    return true;
}

static uint32_t fpSignedMagnitude(uint32_t twos_complement_bits)
{
    return ((twos_complement_bits & UINT32_C(0x80000000)) != 0U)
               ? (~twos_complement_bits + 1U)
               : twos_complement_bits;
}

static bool fpIsObjectValueValid(uint8_t data_type, uint8_t data_len, const uint8_t *value_buf)
{
    static const uint8_t kScalarSizes[FP_VALUE_BYTES] = {0U, 1U, 2U, 4U, 4U, 4U};

    if ((data_type < (uint8_t)FP_VALUE_U8) || (data_type > (uint8_t)FP_VALUE_BYTES) ||
        (data_len < 1U) || (data_len > FP_VALUE_MAX_LEN))
    {
        return false;
    }
    if ((data_type < (uint8_t)FP_VALUE_BYTES) && (data_len != kScalarSizes[data_type]))
    {
        return false;
    }
    /* 拒绝 IEEE-754 float32 NaN / Inf */
    if ((data_type == (uint8_t)FP_VALUE_F32) &&
        ((ByteOrder_ReadLE32(value_buf) & FP_F32_EXP_MASK) == FP_F32_EXP_MASK))
    {
        return false;
    }
    return fpIsZeroBytes(value_buf + data_len, FP_VALUE_MAX_LEN - (unsigned int)data_len);
}

static bool fpIsServiceResultValid(uint8_t flags, uint8_t result)
{
    if (result > (uint8_t)FP_RESULT_READ_ONLY)
    {
        return false;
    }
    if ((flags == FP_FLAG_RESPONSE) && (result == (uint8_t)FP_RESULT_ACCEPTED))
    {
        return true;
    }
    if ((flags == FP_FLAG_RESPONSE_FINAL) && (result != (uint8_t)FP_RESULT_ACCEPTED))
    {
        return true;
    }
    return false;
}

static bool fpIsStateOpChannelValid(uint8_t op, uint8_t channel)
{
    if ((op < (uint8_t)FP_OP_ENABLE) || (op > (uint8_t)FP_OP_LEAVE_MAINTENANCE))
    {
        return false;
    }
    if ((op == (uint8_t)FP_OP_ENABLE) && (channel == FP_CHANNEL_ALL))
    {
        return false;
    }
    if ((op > (uint8_t)FP_OP_DISABLE) && (channel != FP_CHANNEL_ALL))
    {
        return false;
    }
    return true;
}

/* =========================================================================
 * 3. 20 种报文载荷深层合规校验
 * ========================================================================= */

fp_status_t fp_payload_validate(fp_message_type_t type, uint8_t flags, const uint8_t *p)
{
    switch (type)
    {
        case FP_STOP_LATCH:
            if ((p[8] != FP_STOP_CODE_LATCH) ||
                (p[9] < FP_STOP_REASON_MIN) || (p[9] > FP_STOP_REASON_MAX) ||
                !fpIsZeroBytes(p + 10U, 2U))
            {
                return FP_PAYLOAD;
            }
            break;

        case FP_FAULT_EVENT:
            if (((ByteOrder_ReadLE32(p + 8U) & ~FP_FAULT_BITS_MASK) != 0U) ||
                (p[16] > (uint8_t)FP_STATE_MAINTENANCE))
            {
                return FP_PAYLOAD;
            }
            break;

        case FP_STOP_STATUS:
            if ((p[8] > (uint8_t)FP_STATE_MAINTENANCE) || (p[9] > FP_STOP_REASON_MAX))
            {
                return FP_PAYLOAD;
            }
            break;

        case FP_SETPOINT:
        {
            const uint8_t  channel      = p[8];
            const uint8_t  mode         = p[9];
            const uint16_t validity_ms  = ByteOrder_ReadLE16(p + 10U);
            const uint32_t effort_limit = ByteOrder_ReadLE32(p + 24U);
            const uint32_t vel_limit    = ByteOrder_ReadLE32(p + 28U);
            const uint16_t max_validity = (mode == (uint8_t)FP_MODE_POSITION)
                                              ? (uint16_t)FP_SETPOINT_POS_VALIDITY_MAX
                                              : (uint16_t)FP_SETPOINT_DYN_VALIDITY_MAX;

            if ((channel == FP_CHANNEL_ALL) ||
                (mode < (uint8_t)FP_MODE_POSITION) || (mode > (uint8_t)FP_MODE_TORQUE) ||
                (validity_ms < 1U) || (validity_ms > max_validity) ||
                (effort_limit == 0U) || (vel_limit == 0U))
            {
                return FP_PAYLOAD;
            }
            if ((mode == (uint8_t)FP_MODE_POSITION) && !fpIsZeroBytes(p + 16U, 8U))
            {
                return FP_PAYLOAD;
            }
            if ((mode == (uint8_t)FP_MODE_VELOCITY) &&
                (!fpIsZeroBytes(p + 12U, 4U) || !fpIsZeroBytes(p + 20U, 4U) ||
                 (fpSignedMagnitude(ByteOrder_ReadLE32(p + 16U)) > vel_limit)))
            {
                return FP_PAYLOAD;
            }
            if ((mode >= (uint8_t)FP_MODE_CURRENT) &&
                (!fpIsZeroBytes(p + 12U, 8U) ||
                 (fpSignedMagnitude(ByteOrder_ReadLE32(p + 20U)) > effort_limit)))
            {
                return FP_PAYLOAD;
            }
            break;
        }

        case FP_MOTOR_FEEDBACK:
        {
            const uint16_t valid_bits = ByteOrder_ReadLE16(p + 10U);
            if ((p[8] == FP_CHANNEL_ALL) || (p[9] > (uint8_t)FP_STATE_MAINTENANCE) ||
                ((valid_bits & FP_MFB_VALID_RESERVED_MASK) != 0U) ||
                ((ByteOrder_ReadLE32(p + 36U) & ~FP_FAULT_BITS_MASK) != 0U))
            {
                return FP_PAYLOAD;
            }
            for (unsigned int i = 0U; i < 4U; ++i)
            {
                if (((valid_bits & (1U << i)) == 0U) && !fpIsZeroBytes(p + 16U + (4U * i), 4U))
                {
                    return FP_PAYLOAD;
                }
            }
            if (((valid_bits & FP_MFB_VALID_TEMP_BIT) == 0U) && !fpIsZeroBytes(p + 32U, 2U))
            {
                return FP_PAYLOAD;
            }
            if (((valid_bits & FP_MFB_VALID_TIME_BIT) == 0U) && !fpIsZeroBytes(p + 12U, 4U))
            {
                return FP_PAYLOAD;
            }
            if (((valid_bits & FP_MFB_VALID_SEQ_BIT) == 0U) && !fpIsZeroBytes(p + 34U, 2U))
            {
                return FP_PAYLOAD;
            }
            if (((valid_bits & FP_MFB_VALID_MEAS_MASK) == 0U) &&
                (((valid_bits & FP_MFB_VALID_TIME_BIT) != 0U) ||
                 (ByteOrder_ReadLE32(p + 40U) != FP_SAMPLE_AGE_UNKNOWN)))
            {
                return FP_PAYLOAD;
            }
            break;
        }

        case FP_HEARTBEAT:
            if ((p[8] > (uint8_t)FP_STATE_MAINTENANCE) || (p[9] > FP_HEALTH_MAX) ||
                !fpIsZeroBytes(p + 10U, 2U) ||
                ((ByteOrder_ReadLE32(p + 20U) & ~FP_FAULT_BITS_MASK) != 0U))
            {
                return FP_PAYLOAD;
            }
            break;

        case FP_DEVICE_INFO_REQ:
            break;

        case FP_DEVICE_INFO_RESP:
            if (!fpIsZeroBytes(p + 10U, 2U) || !fpIsZeroBytes(p + 42U, 2U) ||
                ((ByteOrder_ReadLE32(p + 32U) & ~FP_CAPABILITIES_MASK) != 0U) ||
                (p[38] == FP_CHANNEL_ALL) || (p[39] == FP_CHANNEL_ALL) ||
                (p[40] == FP_CHANNEL_ALL) || (p[41] == FP_CHANNEL_ALL))
            {
                return FP_PAYLOAD;
            }
            break;

        case FP_SESSION_OPEN:
            break;

        case FP_SESSION_RESP:
            if (!fpIsServiceResultValid(flags, p[8]) || !fpIsZeroBytes(p + 9U, 3U))
            {
                return FP_PAYLOAD;
            }
            break;

        case FP_STATE_COMMAND:
            if (!fpIsZeroBytes(p + 10U, 6U) || !fpIsStateOpChannelValid(p[8], p[9]))
            {
                return FP_PAYLOAD;
            }
            break;

        case FP_COMMAND_RESULT:
            if (!fpIsServiceResultValid(flags, p[10]) ||
                (p[11] > (uint8_t)FP_STATE_MAINTENANCE) ||
                !fpIsZeroBytes(p + 14U, 2U))
            {
                return FP_PAYLOAD;
            }
            /* 错误应答允许原样回显不支持的 op/channel，成功或已受理应答则必须合法 */
            if ((p[10] <= (uint8_t)FP_RESULT_ACCEPTED) && !fpIsStateOpChannelValid(p[8], p[9]))
            {
                return FP_PAYLOAD;
            }
            break;

        case FP_ANGLE_SAMPLE:
        {
            const uint8_t valid_bits = p[9];
            if ((p[8] == FP_CHANNEL_ALL) ||
                ((valid_bits & ~FP_ANGLE_VALID_ALL_MASK) != 0U) ||
                !fpIsZeroBytes(p + 28U, 4U))
            {
                return FP_PAYLOAD;
            }
            if (((valid_bits & FP_ANGLE_VALID_RAW_BIT) == 0U) && !fpIsZeroBytes(p + 16U, 4U))
            {
                return FP_PAYLOAD;
            }
            if (((valid_bits & FP_ANGLE_VALID_CALIB_BIT) == 0U) && !fpIsZeroBytes(p + 20U, 4U))
            {
                return FP_PAYLOAD;
            }
            if (((valid_bits & FP_ANGLE_VALID_CALIB_BIT) != 0U) && (ByteOrder_ReadLE16(p + 10U) == 0U))
            {
                return FP_PAYLOAD;
            }
            if ((valid_bits == 0U) && (ByteOrder_ReadLE32(p + 24U) != FP_SAMPLE_AGE_UNKNOWN))
            {
                return FP_PAYLOAD;
            }
            break;
        }

        case FP_STRAIN_SAMPLE:
        {
            const uint8_t  valid_bits  = p[9];
            const uint16_t status_bits = ByteOrder_ReadLE16(p + 30U);
            if ((p[8] == FP_CHANNEL_ALL) ||
                ((valid_bits & ~FP_STRAIN_VALID_ALL_MASK) != 0U) ||
                ((status_bits & ~FP_STRAIN_STATUS_ALL_MASK) != 0U) ||
                !fpIsZeroBytes(p + 36U, 12U))
            {
                return FP_PAYLOAD;
            }
            for (unsigned int i = 0U; i < 3U; ++i)
            {
                if (((valid_bits & (1U << i)) == 0U) && !fpIsZeroBytes(p + 16U + (4U * i), 4U))
                {
                    return FP_PAYLOAD;
                }
            }
            if (((valid_bits & FP_STRAIN_VALID_TEMP_BIT) == 0U) && !fpIsZeroBytes(p + 28U, 2U))
            {
                return FP_PAYLOAD;
            }
            if (((valid_bits & FP_STRAIN_VALID_CALIB_BIT) != 0U) &&
                ((ByteOrder_ReadLE16(p + 10U) == 0U) || ((status_bits & FP_STRAIN_STATUS_UNCAL_BIT) != 0U)))
            {
                return FP_PAYLOAD;
            }
            if (((status_bits & FP_STRAIN_STATUS_FAULT_MASK) != 0U) &&
                ((valid_bits & FP_STRAIN_VALID_DATA_MASK) != 0U))
            {
                return FP_PAYLOAD;
            }
            if ((valid_bits == 0U) && (ByteOrder_ReadLE32(p + 32U) != FP_SAMPLE_AGE_UNKNOWN))
            {
                return FP_PAYLOAD;
            }
            break;
        }

        case FP_TACTILE_BLOCK:
        {
            const uint8_t count = p[18];
            if ((p[8] == FP_CHANNEL_ALL) ||
                ((p[9] != FP_TACTILE_FORMAT_MN) && (p[9] != FP_TACTILE_FORMAT_RAW_ADC)) ||
                (count < 1U) || (count > FP_TACTILE_MAX_SAMPLES) ||
                ((p[19] & ~FP_TACTILE_FLAGS_LAST_BIT) != 0U))
            {
                return FP_PAYLOAD;
            }
            const uint32_t valid_mask_limit = (UINT32_C(1) << count) - 1U;
            if ((ByteOrder_ReadLE32(p + 20U) & ~valid_mask_limit) != 0U)
            {
                return FP_PAYLOAD;
            }
            for (unsigned int i = count; i < FP_TACTILE_MAX_SAMPLES; ++i)
            {
                if (!fpIsZeroBytes(p + 24U + (2U * i), 2U))
                {
                    return FP_PAYLOAD;
                }
            }
            break;
        }

        case FP_READ_REQ:
            if (p[11] != 0U)
            {
                return FP_PAYLOAD;
            }
            break;

        case FP_WRITE_REQ:
            if (!fpIsZeroBytes(p + 13U, 3U) || !fpIsObjectValueValid(p[11], p[12], p + 16U))
            {
                return FP_PAYLOAD;
            }
            break;

        case FP_OBJECT_RESP:
            if (!fpIsServiceResultValid(flags, p[11]) || !fpIsZeroBytes(p + 14U, 2U))
            {
                return FP_PAYLOAD;
            }
            if (p[11] == (uint8_t)FP_RESULT_OK)
            {
                if (!fpIsObjectValueValid(p[12], p[13], p + 16U))
                {
                    return FP_PAYLOAD;
                }
            }
            else if ((p[12] != 0U) || (p[13] != 0U) || !fpIsZeroBytes(p + 16U, FP_VALUE_MAX_LEN))
            {
                return FP_PAYLOAD;
            }
            break;

        case FP_EXEC_REQ:
            if (p[11] != 0U)
            {
                return FP_PAYLOAD;
            }
            break;

        case FP_EXEC_RESULT:
            if (!fpIsServiceResultValid(flags, p[11]) ||
                (ByteOrder_ReadLE16(p + 18U) > FP_PROGRESS_PERMILLE_MAX))
            {
                return FP_PAYLOAD;
            }
            break;

        default:
            return FP_TOPIC;
    }

    return FP_OK;
}
