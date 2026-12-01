/*!
    \file       finger_protocol.c
    \brief      灵巧手 CAN-FD V2.0 协议栈 - 包络编解码与路由校验实现 (纯 C11)
*/
#include "sdk/protocol/finger_protocol.h"
#include "finger_protocol_internal.h"
#include "plat/base/byte_order.h"
#include <string.h>

/* =========================================================================
 * 1. 内部常量与 20 种报文规格元数据表
 * ========================================================================= */

#define FP_FMASK_NONE          (1U << FP_FLAG_NONE)
#define FP_FMASK_FINAL_RESP    (1U << FP_FLAG_RESPONSE_FINAL)
#define FP_FMASK_RESP_OR_FINAL ((1U << FP_FLAG_RESPONSE) | (1U << FP_FLAG_RESPONSE_FINAL))

typedef struct {
    uint8_t class_id;   /*!< 报文类别 (0..4) */
    uint8_t topic;      /*!< 主题编号 */
    uint8_t priority;   /*!< 法定优先级 (0..7) */
    uint8_t len;        /*!< 法定数据区字节长度 */
    uint8_t to_joint;   /*!< 方向: 1 = 主控 -> 指节, 0 = 指节 -> 主控 */
    uint8_t flags_mask; /*!< 允许的 flags 掩码 (bit N 允许 flags == N) */
    uint8_t service;    /*!< 是否为带 sequence/session 的可靠服务请求 */
} fp_descriptor_t;

static const fp_descriptor_t kDescriptors[FP_MESSAGE_COUNT] = {
    [FP_STOP_LATCH]       = { 0U, 1U, 0U, 12U, 1U, FP_FMASK_NONE,          0U },
    [FP_FAULT_EVENT]      = { 0U, 2U, 1U, 20U, 0U, FP_FMASK_NONE,          0U },
    [FP_STOP_STATUS]      = { 0U, 3U, 2U, 16U, 0U, FP_FMASK_NONE,          0U },
    [FP_SETPOINT]         = { 1U, 1U, 2U, 32U, 1U, FP_FMASK_NONE,          0U },
    [FP_MOTOR_FEEDBACK]   = { 1U, 2U, 2U, 48U, 0U, FP_FMASK_NONE,          0U },
    [FP_HEARTBEAT]        = { 2U, 1U, 3U, 24U, 0U, FP_FMASK_NONE,          0U },
    [FP_DEVICE_INFO_REQ]  = { 2U, 2U, 3U,  8U, 1U, FP_FMASK_NONE,          1U },
    [FP_DEVICE_INFO_RESP] = { 2U, 3U, 3U, 48U, 0U, FP_FMASK_FINAL_RESP,    0U },
    [FP_SESSION_OPEN]     = { 2U, 4U, 3U, 16U, 1U, FP_FMASK_NONE,          1U },
    [FP_SESSION_RESP]     = { 2U, 5U, 3U, 16U, 0U, FP_FMASK_FINAL_RESP,    0U },
    [FP_STATE_COMMAND]    = { 2U, 6U, 3U, 16U, 1U, FP_FMASK_NONE,          1U },
    [FP_COMMAND_RESULT]   = { 2U, 7U, 3U, 20U, 0U, FP_FMASK_RESP_OR_FINAL, 0U },
    [FP_ANGLE_SAMPLE]     = { 3U, 1U, 4U, 32U, 0U, FP_FMASK_NONE,          0U },
    [FP_STRAIN_SAMPLE]    = { 3U, 2U, 4U, 48U, 0U, FP_FMASK_NONE,          0U },
    [FP_TACTILE_BLOCK]    = { 3U, 3U, 4U, 64U, 0U, FP_FMASK_NONE,          0U },
    [FP_READ_REQ]         = { 4U, 1U, 5U, 12U, 1U, FP_FMASK_NONE,          1U },
    [FP_WRITE_REQ]        = { 4U, 2U, 5U, 64U, 1U, FP_FMASK_NONE,          1U },
    [FP_OBJECT_RESP]      = { 4U, 3U, 4U, 64U, 0U, FP_FMASK_FINAL_RESP,    0U },
    [FP_EXEC_REQ]         = { 4U, 4U, 5U, 16U, 1U, FP_FMASK_NONE,          1U },
    [FP_EXEC_RESULT]      = { 4U, 5U, 4U, 20U, 0U, FP_FMASK_RESP_OR_FINAL, 0U }
};

static const uint8_t kDlcLengths[16] = {
    0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U
};

/* =========================================================================
 * 2. 内部包络与路由校验辅助
 * ========================================================================= */

static fp_status_t fpCheckRouteAndMeta(const fp_descriptor_t *desc,
                                       fp_message_type_t      type,
                                       const fp_id_t         *id,
                                       uint8_t                local_node,
                                       uint8_t                flags)
{
    if (desc->to_joint != 0U)
    {
        if ((id->source != FP_NODE_HOST) ||
            (id->destination == FP_NODE_HOST) ||
            (local_node == FP_NODE_HOST))
        {
            return FP_ADDRESS;
        }
        if (id->destination == FP_BROADCAST)
        {
            if (type != FP_STOP_LATCH)
            {
                return FP_ADDRESS;
            }
        }
        else if (id->destination != local_node)
        {
            return FP_ADDRESS;
        }
    }
    else
    {
        if ((id->source == FP_NODE_HOST) ||
            (id->destination != FP_NODE_HOST) ||
            (local_node != FP_NODE_HOST))
        {
            return FP_ADDRESS;
        }
    }

    if (id->priority != desc->priority)
    {
        return FP_PRIORITY;
    }

    if ((flags > FP_FLAG_RESPONSE_FINAL) || ((desc->flags_mask & (1U << flags)) == 0U))
    {
        return FP_FLAGS;
    }

    return FP_OK;
}

static fp_status_t fpCheckEnvelope(const fp_frame_t *f, uint8_t node, fp_rx_info_t *info)
{
    fp_id_t     id;
    fp_status_t status;
    uint8_t     expected_len = 0U;

    if ((f == NULL) || (node > FP_NODE_MAX))
    {
        return FP_ARGUMENT;
    }

    if ((f->ext != 1U) || (f->fdf != 1U) || (f->brs != 1U))
    {
        return FP_LINK;
    }

    if (f->len > FP_MAX_DATA)
    {
        return FP_LENGTH;
    }
    if ((fp_dlc_to_len(f->dlc, &expected_len) != FP_OK) || (expected_len != f->len))
    {
        return FP_LENGTH;
    }

    status = fp_id_decode(f->id, &id);
    if (status != FP_OK)
    {
        return status;
    }

    unsigned int msg_idx = 0U;
    for (; msg_idx < (unsigned int)FP_MESSAGE_COUNT; ++msg_idx)
    {
        if ((id.class_id == kDescriptors[msg_idx].class_id) &&
            (id.topic == kDescriptors[msg_idx].topic))
        {
            break;
        }
    }
    if (msg_idx == (unsigned int)FP_MESSAGE_COUNT)
    {
        return FP_TOPIC;
    }

    const fp_message_type_t type = (fp_message_type_t)msg_idx;
    const fp_descriptor_t  *desc = &kDescriptors[msg_idx];

    /* 按原门禁顺序校验：方向/地址 -> 优先级 -> 帧头长度 -> 协议版本 -> flags -> 法定总长 */
    if (desc->to_joint != 0U)
    {
        if ((id.source != FP_NODE_HOST) || (id.destination == FP_NODE_HOST) || (node == FP_NODE_HOST))
        {
            return FP_ADDRESS;
        }
        if (id.destination == FP_BROADCAST)
        {
            if (type != FP_STOP_LATCH)
            {
                return FP_ADDRESS;
            }
        }
        else if (id.destination != node)
        {
            return FP_ADDRESS;
        }
    }
    else
    {
        if ((id.source == FP_NODE_HOST) || (id.destination != FP_NODE_HOST) || (node != FP_NODE_HOST))
        {
            return FP_ADDRESS;
        }
    }

    if (id.priority != desc->priority)
    {
        return FP_PRIORITY;
    }

    if (f->len < 8U)
    {
        return FP_LENGTH;
    }

    if (f->data[0] != FP_PROTOCOL_MAJOR)
    {
        return FP_VERSION;
    }

    if ((f->data[1] > FP_FLAG_RESPONSE_FINAL) || ((desc->flags_mask & (1U << f->data[1])) == 0U))
    {
        return FP_FLAGS;
    }

    info->id                   = id;
    info->sequence             = ByteOrder_ReadLE16(f->data + 2U);
    info->session_id           = ByteOrder_ReadLE32(f->data + 4U);
    info->type                 = type;
    info->service_header_valid = desc->service;

    if (f->len != desc->len)
    {
        return FP_LENGTH;
    }

    return FP_OK;
}

/* =========================================================================
 * 3. 公共校验与编解码 API
 * ========================================================================= */

fp_status_t fp_validate_frame(const fp_frame_t *frame, uint8_t local_node, fp_rx_info_t *info)
{
    fp_rx_info_t temp_info;
    memset(&temp_info, 0, sizeof(temp_info));

    fp_status_t status = fpCheckEnvelope(frame, local_node, &temp_info);
    if (status == FP_OK)
    {
        status = fp_payload_validate(temp_info.type, frame->data[1], frame->data);
    }

    temp_info.status = status;
    if (info != NULL)
    {
        *info = temp_info;
    }
    return status;
}

fp_status_t fp_encode(const fp_message_t *message, fp_frame_t *frame)
{
    if ((message == NULL) || (frame == NULL))
    {
        return FP_ARGUMENT;
    }
    if ((unsigned int)message->type >= (unsigned int)FP_MESSAGE_COUNT)
    {
        return FP_TOPIC;
    }

    const fp_descriptor_t *desc = &kDescriptors[message->type];
    if ((message->id.class_id != desc->class_id) || (message->id.topic != desc->topic))
    {
        return FP_TOPIC;
    }

    fp_frame_t temp_frame;
    memset(&temp_frame, 0, sizeof(temp_frame));

    fp_status_t status = fp_id_encode(&message->id, &temp_frame.id);
    if (status != FP_OK)
    {
        return status;
    }

    /* 直接复用已知 desc 做发送前路由/优先级/标志位自检，避免重复解码 ID 与扫表 */
    uint8_t expected_local_node = FP_NODE_HOST;
    if (desc->to_joint != 0U)
    {
        expected_local_node = (message->id.destination == FP_BROADCAST) ? 1U : message->id.destination;
    }
    status = fpCheckRouteAndMeta(desc, message->type, &message->id, expected_local_node, message->flags);
    if (status != FP_OK)
    {
        return status;
    }

    temp_frame.ext = 1U;
    temp_frame.fdf = 1U;
    temp_frame.brs = 1U;
    temp_frame.len = desc->len;

    status = fp_len_to_dlc(temp_frame.len, &temp_frame.dlc);
    if (status != FP_OK)
    {
        return status;
    }

    temp_frame.data[0] = FP_PROTOCOL_MAJOR;
    temp_frame.data[1] = message->flags;
    ByteOrder_WriteLE16(temp_frame.data + 2U, message->sequence);
    ByteOrder_WriteLE32(temp_frame.data + 4U, message->session_id);

    fp_payload_encode(message, temp_frame.data);

    status = fp_payload_validate(message->type, message->flags, temp_frame.data);
    if (status != FP_OK)
    {
        return status;
    }

    *frame = temp_frame;
    return FP_OK;
}

fp_status_t fp_decode(const fp_frame_t *frame,
                      uint8_t           local_node,
                      fp_message_t     *message,
                      fp_rx_info_t     *info)
{
    if (message == NULL)
    {
        if (info != NULL)
        {
            memset(info, 0, sizeof(*info));
            info->status = FP_ARGUMENT;
        }
        return FP_ARGUMENT;
    }

    fp_rx_info_t      rx_info;
    const fp_status_t status = fp_validate_frame(frame, local_node, &rx_info);
    if (info != NULL)
    {
        *info = rx_info;
    }
    if (status != FP_OK)
    {
        return status;
    }

    memset(message, 0, sizeof(*message));
    message->type       = rx_info.type;
    message->id         = rx_info.id;
    message->flags      = frame->data[1];
    message->sequence   = rx_info.sequence;
    message->session_id = rx_info.session_id;

    fp_payload_decode(message, frame->data);
    return FP_OK;
}

/* =========================================================================
 * 4. 29 位 CAN-ID 与 CAN-FD DLC 编解码
 * ========================================================================= */

fp_status_t fp_id_encode(const fp_id_t *fields, uint32_t *id)
{
    if ((fields == NULL) || (id == NULL))
    {
        return FP_ARGUMENT;
    }
    if ((fields->priority > 7U) || (fields->class_id > 15U))
    {
        return FP_ARGUMENT;
    }
    if ((fields->source > FP_NODE_MAX) || (fields->destination > FP_BROADCAST))
    {
        return FP_ADDRESS;
    }

    *id = (((uint32_t)fields->priority & 0x07U) << 26U) |
          (((uint32_t)fields->class_id & 0x0FU) << 22U) |
          (((uint32_t)fields->source & 0x7FU) << 15U) |
          (((uint32_t)fields->destination & 0x7FU) << 8U) |
          ((uint32_t)fields->topic & 0xFFU);
    return FP_OK;
}

fp_status_t fp_id_decode(uint32_t id, fp_id_t *fields)
{
    if ((fields == NULL) || (id > 0x1FFFFFFFU))
    {
        return FP_ARGUMENT;
    }

    fp_id_t decoded;
    decoded.priority    = (uint8_t)((id >> 26U) & 0x07U);
    decoded.class_id    = (uint8_t)((id >> 22U) & 0x0FU);
    decoded.source      = (uint8_t)((id >> 15U) & 0x7FU);
    decoded.destination = (uint8_t)((id >> 8U) & 0x7FU);
    decoded.topic       = (uint8_t)(id & 0xFFU);

    if (decoded.source == FP_BROADCAST)
    {
        return FP_ADDRESS;
    }

    *fields = decoded;
    return FP_OK;
}

fp_status_t fp_dlc_to_len(uint8_t dlc, uint8_t *len)
{
    if (len == NULL)
    {
        return FP_ARGUMENT;
    }
    if (dlc > 15U)
    {
        return FP_LENGTH;
    }
    *len = kDlcLengths[dlc];
    return FP_OK;
}

fp_status_t fp_len_to_dlc(uint8_t len, uint8_t *dlc)
{
    if (dlc == NULL)
    {
        return FP_ARGUMENT;
    }
    for (uint8_t i = 0U; i < 16U; ++i)
    {
        if (kDlcLengths[i] == len)
        {
            *dlc = i;
            return FP_OK;
        }
    }
    return FP_LENGTH;
}
