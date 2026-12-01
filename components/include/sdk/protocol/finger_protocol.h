/*!
    \file       finger_protocol.h
    \brief      灵巧手 CAN-FD V2.0 业务协议栈公共接口 (纯 C11)
    \details    1. 纯无状态编解码与静态线格式合法性校验库，零 MCU / RTOS / 总线驱动依赖；
                2. 覆盖全部 20 种标准报文 (急停/控制/反馈/心跳/会话/传感/对象字典)；
                3. 校验成功仅表示静态线协议合规，会话/状态机/硬件权限由上层应用裁决。
*/
#ifndef SDK_PROTOCOL_FINGER_PROTOCOL_H
#define SDK_PROTOCOL_FINGER_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. 协议常量与标志位定义
 * ========================================================================= */

#define FP_PROTOCOL_MAJOR         (2U)
#define FP_TACTILE_FORMAT_MN      (1U)
#define FP_TACTILE_FORMAT_RAW_ADC (2U)
#define FP_MAX_DATA               (64U)
#define FP_NODE_HOST              (0U)
#define FP_NODE_MAX               (126U)
#define FP_BROADCAST              (127U)
#define FP_CHANNEL_ALL            (255U)
#define FP_TACTILE_MAX_SAMPLES    (20U)
#define FP_VALUE_MAX_LEN          (48U)

#define FP_FLAG_NONE              (0U)
#define FP_FLAG_RESPONSE          (1U)
#define FP_FLAG_FINAL             (2U)
#define FP_FLAG_RESPONSE_FINAL    (FP_FLAG_RESPONSE | FP_FLAG_FINAL)

/* =========================================================================
 * 2. 枚举类型定义
 * ========================================================================= */

typedef enum {
    FP_MODE_POSITION = 1,
    FP_MODE_VELOCITY = 2,
    FP_MODE_CURRENT  = 3,
    FP_MODE_TORQUE   = 4
} fp_mode_t;

typedef enum {
    FP_STATE_BOOT = 0,
    FP_STATE_STANDBY,
    FP_STATE_ENABLED,
    FP_STATE_CALIBRATING,
    FP_STATE_FAULT,
    FP_STATE_STOPPED,
    FP_STATE_MAINTENANCE
} fp_state_t;

typedef enum {
    FP_OP_ENABLE = 1,
    FP_OP_DISABLE,
    FP_OP_CLEAR_FAULT,
    FP_OP_RESET_STOP,
    FP_OP_ENTER_MAINTENANCE,
    FP_OP_LEAVE_MAINTENANCE
} fp_operation_t;

/*! \brief 线协议服务应答结果码（区别于本地 API 返回码 fp_status_t） */
typedef enum {
    FP_RESULT_OK = 0,
    FP_RESULT_ACCEPTED,
    FP_RESULT_BAD_LENGTH,
    FP_RESULT_BAD_VALUE,
    FP_RESULT_UNSUPPORTED,
    FP_RESULT_WRONG_STATE,
    FP_RESULT_BUSY,
    FP_RESULT_HARDWARE_FAULT,
    FP_RESULT_TIMEOUT,
    FP_RESULT_SESSION_MISMATCH,
    FP_RESULT_SEQUENCE_CONFLICT,
    FP_RESULT_READ_ONLY
} fp_result_t;

typedef enum {
    FP_VALUE_U8 = 1,
    FP_VALUE_U16,
    FP_VALUE_U32,
    FP_VALUE_I32,
    FP_VALUE_F32,
    FP_VALUE_BYTES
} fp_value_type_t;

typedef enum {
    FP_OK = 0,
    FP_ARGUMENT,
    FP_LINK,
    FP_ADDRESS,
    FP_TOPIC,
    FP_PRIORITY,
    FP_VERSION,
    FP_FLAGS,
    FP_LENGTH,
    FP_PAYLOAD,
    FP_BUSY,
    FP_IO
} fp_status_t;

typedef enum {
    FP_STOP_LATCH = 0,
    FP_FAULT_EVENT,
    FP_STOP_STATUS,
    FP_SETPOINT,
    FP_MOTOR_FEEDBACK,
    FP_HEARTBEAT,
    FP_DEVICE_INFO_REQ,
    FP_DEVICE_INFO_RESP,
    FP_SESSION_OPEN,
    FP_SESSION_RESP,
    FP_STATE_COMMAND,
    FP_COMMAND_RESULT,
    FP_ANGLE_SAMPLE,
    FP_STRAIN_SAMPLE,
    FP_TACTILE_BLOCK,
    FP_READ_REQ,
    FP_WRITE_REQ,
    FP_OBJECT_RESP,
    FP_EXEC_REQ,
    FP_EXEC_RESULT,
    FP_MESSAGE_COUNT
} fp_message_type_t;

/* =========================================================================
 * 3. CAN-ID、原始帧与接收诊断结构
 * ========================================================================= */

typedef struct {
    uint8_t priority;    /*!< 优先级 (0..7) */
    uint8_t class_id;    /*!< 报文大类 (0..15) */
    uint8_t source;      /*!< 源节点地址 (0..126) */
    uint8_t destination; /*!< 目的节点地址 (0..127) */
    uint8_t topic;       /*!< 主题编号 (0..255) */
} fp_id_t;

typedef struct {
    uint32_t id;
    uint8_t  dlc;
    uint8_t  len;
    uint8_t  ext;
    uint8_t  fdf;
    uint8_t  brs;
    uint8_t  data[FP_MAX_DATA];
} fp_frame_t;

/*! \brief 接收帧校验诊断信息（仅表示静态结构合规，不代表执行权限） */
typedef struct {
    fp_status_t       status;
    uint8_t           service_header_valid;
    fp_id_t           id;
    uint16_t          sequence;
    uint32_t          session_id;
    fp_message_type_t type;
} fp_rx_info_t;

/* =========================================================================
 * 4. 20 种业务报文载荷结构
 * ========================================================================= */

typedef struct {
    uint8_t stop_code;
    uint8_t reason;
} fp_stop_latch_t;

typedef struct {
    uint32_t fault_bits;
    uint32_t event_time_us;
    uint8_t  state;
    uint8_t  channel;
    uint16_t detail;
} fp_fault_event_t;

typedef struct {
    uint8_t  state;
    uint8_t  reason;
    uint16_t stop_sequence;
    uint32_t sample_time_us;
} fp_stop_status_t;

typedef struct {
    uint8_t  motor_channel;
    uint8_t  mode;
    uint16_t validity_ms;
    int32_t  position_urad;
    int32_t  velocity_urad_s;
    int32_t  effort;
    uint32_t effort_limit;
    uint32_t velocity_limit_urad_s;
} fp_setpoint_t;

typedef struct {
    uint8_t  motor_channel;
    uint8_t  state;
    uint16_t valid_bits;
    uint32_t sample_time_us;
    int32_t  position_urad;
    int32_t  velocity_urad_s;
    int32_t  current_mA;
    int32_t  torque_uNm;
    int16_t  temperature_cdegC;
    uint16_t last_applied_sequence;
    uint32_t fault_bits;
    uint32_t sample_age_us;
    uint16_t rejected_setpoint_count;
    uint16_t skipped_setpoint_count;
} fp_motor_feedback_t;

typedef struct {
    uint8_t  state;
    uint8_t  health;
    uint32_t uptime_ms;
    uint32_t boot_counter;
    uint32_t fault_bits;
} fp_heartbeat_t;

typedef struct {
    uint8_t  protocol_minor;
    uint8_t  hardware_revision;
    uint8_t  firmware_version[4];
    uint8_t  device_uid[16];
    uint32_t capabilities;
    uint16_t max_setpoint_hz;
    uint8_t  motor_count;
    uint8_t  angle_count;
    uint8_t  strain_count;
    uint8_t  tactile_array_count;
    uint32_t boot_counter;
} fp_device_info_resp_t;

typedef struct {
    uint32_t boot_counter;
    uint32_t nonce;
} fp_session_open_t;

typedef struct {
    uint8_t  result;
    uint32_t nonce;
} fp_session_resp_t;

typedef struct {
    uint8_t operation;
    uint8_t motor_channel;
} fp_state_command_t;

typedef struct {
    uint8_t  operation;
    uint8_t  channel;
    uint8_t  result;
    uint8_t  state;
    uint16_t detail;
    uint32_t board_time_us;
} fp_command_result_t;

typedef struct {
    uint8_t  channel;
    uint8_t  valid_bits;
    uint16_t calibration_revision;
    uint32_t sample_time_us;
    uint32_t raw_angle_count;
    int32_t  joint_angle_urad;
    uint32_t sample_age_us;
} fp_angle_sample_t;

typedef struct {
    uint8_t  channel;
    uint8_t  valid_bits;
    uint16_t calibration_revision;
    uint32_t sample_time_us;
    int32_t  raw_adc_count;
    int32_t  strain_nstrain;
    int32_t  calibrated_value;
    int16_t  temperature_cdegC;
    uint16_t status_bits;
    uint32_t sample_age_us;
} fp_strain_sample_t;

typedef struct {
    uint8_t  array_channel;
    uint8_t  format;
    uint16_t frame_index;
    uint32_t sample_time_us;
    uint16_t start_element;
    uint8_t  count;
    uint8_t  block_flags;
    uint32_t valid_mask;
    uint16_t samples_mN[FP_TACTILE_MAX_SAMPLES];
} fp_tactile_block_t;

typedef struct {
    uint16_t index;
    uint8_t  subindex;
} fp_read_req_t;

typedef struct {
    uint16_t index;
    uint8_t  subindex;
    uint8_t  data_type;
    uint8_t  data_len;
    uint8_t  value[FP_VALUE_MAX_LEN];
} fp_write_req_t;

typedef struct {
    uint16_t index;
    uint8_t  subindex;
    uint8_t  result;
    uint8_t  data_type;
    uint8_t  data_len;
    uint8_t  value[FP_VALUE_MAX_LEN];
} fp_object_resp_t;

typedef struct {
    uint16_t index;
    uint8_t  subindex;
    uint32_t argument;
} fp_exec_req_t;

typedef struct {
    uint16_t index;
    uint8_t  subindex;
    uint8_t  result;
    uint32_t operation_id;
    uint16_t detail;
    uint16_t progress_permille;
} fp_exec_result_t;

typedef union {
    fp_stop_latch_t       stop_latch;
    fp_fault_event_t      fault_event;
    fp_stop_status_t      stop_status;
    fp_setpoint_t         setpoint;
    fp_motor_feedback_t   motor_feedback;
    fp_heartbeat_t        heartbeat;
    fp_device_info_resp_t device_info_resp;
    fp_session_open_t     session_open;
    fp_session_resp_t     session_resp;
    fp_state_command_t    state_command;
    fp_command_result_t   command_result;
    fp_angle_sample_t     angle_sample;
    fp_strain_sample_t    strain_sample;
    fp_tactile_block_t    tactile_block;
    fp_read_req_t         read_req;
    fp_write_req_t        write_req;
    fp_object_resp_t      object_resp;
    fp_exec_req_t         exec_req;
    fp_exec_result_t      exec_result;
} fp_payload_t;

typedef struct {
    fp_id_t           id;
    fp_message_type_t type;
    uint8_t           flags;
    uint16_t          sequence;
    uint32_t          session_id;
    fp_payload_t      payload;
} fp_message_t;

/* =========================================================================
 * 5. 核心公共 API
 * ========================================================================= */

fp_status_t fp_id_encode(const fp_id_t *fields, uint32_t *id);
fp_status_t fp_id_decode(uint32_t id, fp_id_t *fields);
fp_status_t fp_dlc_to_len(uint8_t dlc, uint8_t *len);
fp_status_t fp_len_to_dlc(uint8_t len, uint8_t *dlc);

fp_status_t fp_validate_frame(const fp_frame_t *frame, uint8_t local_node, fp_rx_info_t *info);
fp_status_t fp_encode(const fp_message_t *message, fp_frame_t *frame);

/*!
    \brief      校验并解包接收帧（校验失败时保证不改动 *message；若传入 info 则每次清零重写）
*/
fp_status_t fp_decode(const fp_frame_t *frame,
                      uint8_t           local_node,
                      fp_message_t     *message,
                      fp_rx_info_t     *info);

#ifdef __cplusplus
}
#endif

#endif /* SDK_PROTOCOL_FINGER_PROTOCOL_H */
