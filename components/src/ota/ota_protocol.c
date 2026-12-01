/*!
    \file       ota_protocol.c
    \brief      跨 App 与 Bootloader 通用 OTA CAN 协议编解码与帧识别实现 (纯 C11)
*/
#include "sdk/ota/ota_protocol.h"
#include "plat/base/byte_order.h"
#include <string.h>

bool ota_is_enter_frame(uint32_t can_id, uint8_t node)
{
    return (can_id == ota_can_id_req(node, OTA_TOPIC_ENTER));
}

bool ota_is_info_frame(uint32_t can_id, uint8_t node)
{
    return (can_id == ota_can_id_req(node, OTA_TOPIC_INFO));
}

bool ota_parse_enter_req(uint32_t         can_id,
                         const uint8_t   *data,
                         uint8_t          len,
                         uint8_t          node,
                         ota_enter_req_t *out_req)
{
    if ((data == NULL) || (len != 32U))
    {
        return false;
    }

    if (!ota_is_enter_frame(can_id, node))
    {
        return false;
    }

    if ((data[0] != 1U) || (data[1] != 0U))
    {
        return false;
    }

    const uint32_t token = ByteOrder_ReadLE32(data + 4U);
    if (token == 0U)
    {
        return false;
    }

    for (uint32_t i = 24U; i < 32U; ++i)
    {
        if (data[i] != 0U)
        {
            return false;
        }
    }

    if (out_req != NULL)
    {
        out_req->token = token;
        memcpy(out_req->echo_header, data, 8U);
        memcpy(out_req->device_uid, data + 8U, 12U);
        out_req->boot_counter = ByteOrder_ReadLE32(data + 20U);
    }

    return true;
}

bool ota_parse_info_req(uint32_t       can_id,
                        const uint8_t *data,
                        uint8_t        len,
                        uint8_t        node,
                        uint32_t      *out_token,
                        uint8_t        out_echo_header[8])
{
    if ((data == NULL) || (len != 8U))
    {
        return false;
    }

    if (!ota_is_info_frame(can_id, node))
    {
        return false;
    }

    if ((data[0] != 1U) || (data[1] != 0U))
    {
        return false;
    }

    const uint32_t token = ByteOrder_ReadLE32(data + 4U);
    if (token == 0U)
    {
        return false;
    }

    if (out_token != NULL)
    {
        *out_token = token;
    }

    if (out_echo_header != NULL)
    {
        memcpy(out_echo_header, data, 8U);
    }

    return true;
}

void ota_build_enter_req(ota_frame_t  *out_frame,
                         uint8_t       node,
                         uint32_t      token,
                         const uint8_t device_uid[12],
                         uint32_t      boot_counter)
{
    if (out_frame == NULL)
    {
        return;
    }

    memset(out_frame, 0, sizeof(*out_frame));
    out_frame->id  = ota_can_id_req(node, OTA_TOPIC_ENTER);
    out_frame->len = 32U;

    out_frame->data[0] = 1U;
    out_frame->data[1] = 0U;
    ByteOrder_WriteLE32(out_frame->data + 4U, token);

    if (device_uid != NULL)
    {
        memcpy(out_frame->data + 8U, device_uid, 12U);
    }

    ByteOrder_WriteLE32(out_frame->data + 20U, boot_counter);
}

void ota_build_enter_reply(ota_frame_t  *out_frame,
                           uint8_t       node,
                           const uint8_t echo_header[8],
                           uint32_t      boot_counter,
                           uint8_t       status)
{
    if (out_frame == NULL)
    {
        return;
    }

    memset(out_frame, 0, sizeof(*out_frame));
    out_frame->id  = ota_can_id_resp(node, OTA_RESP_TYPE_ENTER);
    out_frame->len = 16U;

    if (echo_header != NULL)
    {
        memcpy(out_frame->data, echo_header, 8U);
    }

    out_frame->data[8] = OTA_TOPIC_ENTER;
    out_frame->data[9] = status;

    ByteOrder_WriteLE32(out_frame->data + 12U, boot_counter);
}

void ota_build_info_resp(ota_frame_t                  *out_frame,
                         uint8_t                       node,
                         const uint8_t                 echo_header[8],
                         const ota_info_resp_params_t *params)
{
    if (out_frame == NULL)
    {
        return;
    }

    memset(out_frame, 0, sizeof(*out_frame));
    out_frame->id  = ota_can_id_resp(node, OTA_RESP_TYPE_INFO);
    out_frame->len = 32U;

    if (echo_header != NULL)
    {
        memcpy(out_frame->data, echo_header, 8U);
    }

    if (params != NULL)
    {
        if (params->device_uid != NULL)
        {
            memcpy(out_frame->data + 8U, params->device_uid, 12U);
        }

        ByteOrder_WriteLE32(out_frame->data + 20U, params->boot_counter);
        ByteOrder_WriteLE32(out_frame->data + 24U, params->max_app_size);
        out_frame->data[28] = params->is_ready;
        out_frame->data[29] = OTA_INFO_PROTOCOL_VERSION;
    }
}
