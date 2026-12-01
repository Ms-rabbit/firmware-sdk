/*!
    \file       finger_protocol_internal.h
    \brief      灵巧手 CAN-FD V2.0 协议内部子模块前向声明
    \details    所有小端字节序编解码统一复用 plat/base/byte_order.h，本文件不再重复定义。
*/
#ifndef SDK_PROTOCOL_FINGER_PROTOCOL_INTERNAL_H
#define SDK_PROTOCOL_FINGER_PROTOCOL_INTERNAL_H

#include "sdk/protocol/finger_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

void        fp_payload_encode(const fp_message_t *message, uint8_t *data);
void        fp_payload_decode(fp_message_t *message, const uint8_t *data);
fp_status_t fp_payload_validate(fp_message_type_t type, uint8_t flags, const uint8_t *data);

#ifdef __cplusplus
}
#endif

#endif /* SDK_PROTOCOL_FINGER_PROTOCOL_INTERNAL_H */
