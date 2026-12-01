/*!
    \file       ota_protocol.h
    \brief      跨 App 与 Bootloader 通用 OTA CAN 协议编解码与帧识别 (纯 C11)
    \details    1. 零芯片寄存器、零 RTOS 依赖，仅依赖 plat::base 端序工具；
                2. 内聚 OTA CAN ID 生成/匹配、Enter Request/Reply 与 Info Request/Response 编解码；
                3. 兼容提醒：当前线协议 ota_can_id_req/resp 对 node 采用 4-bit 掩码 (& 0x0FU，节点 1..15)，
                   若后续扩展至 7-bit 节点 (1..126) 需与上位机 OTA 工具同步升级。
*/
#ifndef SDK_OTA_OTA_PROTOCOL_H
#define SDK_OTA_OTA_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* CAN 优先级与类别基地址: (6U << 26) | (6U << 22) = 0x19800000U */
#define OTA_CAN_PRIORITY_BITS       UINT32_C(0x19800000)

/* OTA 话题 (Topic) 定义 (Host -> Node) */
#define OTA_TOPIC_BEGIN             (1U)
#define OTA_TOPIC_DATA              (2U)
#define OTA_TOPIC_FINISH            (3U)
#define OTA_TOPIC_REBOOT            (4U)
#define OTA_TOPIC_INFO              (5U)
#define OTA_TOPIC_ENTER             (6U)

/* OTA 响应类型定义 (Node -> Host) */
#define OTA_RESP_TYPE_DOWNLOAD      (128U) /*!< 0x80: 对应 Topic 1..4 */
#define OTA_RESP_TYPE_INFO          (129U) /*!< 0x81: 对应 Topic 5 */
#define OTA_RESP_TYPE_ENTER         (130U) /*!< 0x82: 对应 Topic 6 */

/* OTA 准入状态码定义 */
#define OTA_ENTER_STATUS_OK          (0U) /*!< 批准进入 OTA */
#define OTA_ENTER_STATUS_CREDENTIALS (2U) /*!< 设备凭据 (UID / BootCounter) 不匹配 */
#define OTA_ENTER_STATUS_BUSY        (3U) /*!< 设备繁忙或停机超时 */
#define OTA_ENTER_STATUS_UNSUPPORTED (4U) /*!< 固件不支持 OTA */

/* Bootloader 握手协议特征字节 */
#define OTA_INFO_PROTOCOL_VERSION   (0xB1U)

/* 通用 OTA CAN 帧格式 (与 Bootloader 下载帧内存布局兼容) */
typedef struct {
    uint32_t id;
    uint8_t  len;
    uint8_t  data[64];
} ota_frame_t;

/* 解析后的 Enter Request 结构体 */
typedef struct {
    uint32_t token;
    uint8_t  device_uid[12];
    uint32_t boot_counter;
    uint8_t  echo_header[8];
} ota_enter_req_t;

/* Info Response 入参结构体 */
typedef struct {
    const uint8_t *device_uid;   /*!< 12 字节设备 UID */
    uint32_t       boot_counter; /*!< 当前启动计数 */
    uint32_t       max_app_size; /*!< 最大 APP 固件空间 (字节) */
    uint8_t        is_ready;     /*!< 维护模式就绪标志 */
} ota_info_resp_params_t;

/* =========================================================================
 * 1. CAN ID 生成与匹配
 * ========================================================================= */

static inline uint32_t ota_can_id_req(uint8_t node, uint8_t topic)
{
    return OTA_CAN_PRIORITY_BITS | (((uint32_t)node & 0x0FU) << 8U) | (uint32_t)topic;
}

static inline uint32_t ota_can_id_resp(uint8_t node, uint8_t resp_type)
{
    return OTA_CAN_PRIORITY_BITS | (((uint32_t)node & 0x0FU) << 15U) | (uint32_t)resp_type;
}

bool ota_is_enter_frame(uint32_t can_id, uint8_t node);
bool ota_is_info_frame(uint32_t can_id, uint8_t node);

/* =========================================================================
 * 2. 帧解析
 * ========================================================================= */

bool ota_parse_enter_req(uint32_t         can_id,
                         const uint8_t   *data,
                         uint8_t          len,
                         uint8_t          node,
                         ota_enter_req_t *out_req);

bool ota_parse_info_req(uint32_t       can_id,
                        const uint8_t *data,
                        uint8_t        len,
                        uint8_t        node,
                        uint32_t      *out_token,
                        uint8_t        out_echo_header[8]);

/* =========================================================================
 * 3. 帧构建
 * ========================================================================= */

void ota_build_enter_req(ota_frame_t  *out_frame,
                         uint8_t       node,
                         uint32_t      token,
                         const uint8_t device_uid[12],
                         uint32_t      boot_counter);

void ota_build_enter_reply(ota_frame_t  *out_frame,
                           uint8_t       node,
                           const uint8_t echo_header[8],
                           uint32_t      boot_counter,
                           uint8_t       status);

void ota_build_info_resp(ota_frame_t                  *out_frame,
                         uint8_t                       node,
                         const uint8_t                 echo_header[8],
                         const ota_info_resp_params_t *params);

#ifdef __cplusplus
}
#endif

#endif /* SDK_OTA_OTA_PROTOCOL_H */
