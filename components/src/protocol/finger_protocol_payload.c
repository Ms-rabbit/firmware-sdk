/*!
    \file       finger_protocol_payload.c
    \brief      灵巧手 CAN-FD V2.0 协议栈 - 20 种报文载荷序列化与反序列化 (纯 C11)
*/
#include "finger_protocol_internal.h"
#include "plat/base/byte_order.h"
#include <string.h>

void fp_payload_encode(const fp_message_t *m, uint8_t *p)
{
    switch (m->type)
    {
        case FP_STOP_LATCH:
            p[8] = m->payload.stop_latch.stop_code;
            p[9] = m->payload.stop_latch.reason;
            break;

        case FP_FAULT_EVENT:
            ByteOrder_WriteLE32(p + 8U, m->payload.fault_event.fault_bits);
            ByteOrder_WriteLE32(p + 12U, m->payload.fault_event.event_time_us);
            p[16] = m->payload.fault_event.state;
            p[17] = m->payload.fault_event.channel;
            ByteOrder_WriteLE16(p + 18U, m->payload.fault_event.detail);
            break;

        case FP_STOP_STATUS:
            p[8] = m->payload.stop_status.state;
            p[9] = m->payload.stop_status.reason;
            ByteOrder_WriteLE16(p + 10U, m->payload.stop_status.stop_sequence);
            ByteOrder_WriteLE32(p + 12U, m->payload.stop_status.sample_time_us);
            break;

        case FP_SETPOINT:
            p[8] = m->payload.setpoint.motor_channel;
            p[9] = m->payload.setpoint.mode;
            ByteOrder_WriteLE16(p + 10U, m->payload.setpoint.validity_ms);
            ByteOrder_WriteLE32S(p + 12U, m->payload.setpoint.position_urad);
            ByteOrder_WriteLE32S(p + 16U, m->payload.setpoint.velocity_urad_s);
            ByteOrder_WriteLE32S(p + 20U, m->payload.setpoint.effort);
            ByteOrder_WriteLE32(p + 24U, m->payload.setpoint.effort_limit);
            ByteOrder_WriteLE32(p + 28U, m->payload.setpoint.velocity_limit_urad_s);
            break;

        case FP_MOTOR_FEEDBACK:
            p[8] = m->payload.motor_feedback.motor_channel;
            p[9] = m->payload.motor_feedback.state;
            ByteOrder_WriteLE16(p + 10U, m->payload.motor_feedback.valid_bits);
            ByteOrder_WriteLE32(p + 12U, m->payload.motor_feedback.sample_time_us);
            ByteOrder_WriteLE32S(p + 16U, m->payload.motor_feedback.position_urad);
            ByteOrder_WriteLE32S(p + 20U, m->payload.motor_feedback.velocity_urad_s);
            ByteOrder_WriteLE32S(p + 24U, m->payload.motor_feedback.current_mA);
            ByteOrder_WriteLE32S(p + 28U, m->payload.motor_feedback.torque_uNm);
            ByteOrder_WriteLE16S(p + 32U, m->payload.motor_feedback.temperature_cdegC);
            ByteOrder_WriteLE16(p + 34U, m->payload.motor_feedback.last_applied_sequence);
            ByteOrder_WriteLE32(p + 36U, m->payload.motor_feedback.fault_bits);
            ByteOrder_WriteLE32(p + 40U, m->payload.motor_feedback.sample_age_us);
            ByteOrder_WriteLE16(p + 44U, m->payload.motor_feedback.rejected_setpoint_count);
            ByteOrder_WriteLE16(p + 46U, m->payload.motor_feedback.skipped_setpoint_count);
            break;

        case FP_HEARTBEAT:
            p[8] = m->payload.heartbeat.state;
            p[9] = m->payload.heartbeat.health;
            ByteOrder_WriteLE32(p + 12U, m->payload.heartbeat.uptime_ms);
            ByteOrder_WriteLE32(p + 16U, m->payload.heartbeat.boot_counter);
            ByteOrder_WriteLE32(p + 20U, m->payload.heartbeat.fault_bits);
            break;

        case FP_DEVICE_INFO_REQ:
            break;

        case FP_DEVICE_INFO_RESP:
            p[8] = m->payload.device_info_resp.protocol_minor;
            p[9] = m->payload.device_info_resp.hardware_revision;
            memcpy(p + 12U, m->payload.device_info_resp.firmware_version, 4U);
            memcpy(p + 16U, m->payload.device_info_resp.device_uid, 16U);
            ByteOrder_WriteLE32(p + 32U, m->payload.device_info_resp.capabilities);
            ByteOrder_WriteLE16(p + 36U, m->payload.device_info_resp.max_setpoint_hz);
            p[38] = m->payload.device_info_resp.motor_count;
            p[39] = m->payload.device_info_resp.angle_count;
            p[40] = m->payload.device_info_resp.strain_count;
            p[41] = m->payload.device_info_resp.tactile_array_count;
            ByteOrder_WriteLE32(p + 44U, m->payload.device_info_resp.boot_counter);
            break;

        case FP_SESSION_OPEN:
            ByteOrder_WriteLE32(p + 8U, m->payload.session_open.boot_counter);
            ByteOrder_WriteLE32(p + 12U, m->payload.session_open.nonce);
            break;

        case FP_SESSION_RESP:
            p[8] = m->payload.session_resp.result;
            ByteOrder_WriteLE32(p + 12U, m->payload.session_resp.nonce);
            break;

        case FP_STATE_COMMAND:
            p[8] = m->payload.state_command.operation;
            p[9] = m->payload.state_command.motor_channel;
            break;

        case FP_COMMAND_RESULT:
            p[8]  = m->payload.command_result.operation;
            p[9]  = m->payload.command_result.channel;
            p[10] = m->payload.command_result.result;
            p[11] = m->payload.command_result.state;
            ByteOrder_WriteLE16(p + 12U, m->payload.command_result.detail);
            ByteOrder_WriteLE32(p + 16U, m->payload.command_result.board_time_us);
            break;

        case FP_ANGLE_SAMPLE:
            p[8] = m->payload.angle_sample.channel;
            p[9] = m->payload.angle_sample.valid_bits;
            ByteOrder_WriteLE16(p + 10U, m->payload.angle_sample.calibration_revision);
            ByteOrder_WriteLE32(p + 12U, m->payload.angle_sample.sample_time_us);
            ByteOrder_WriteLE32(p + 16U, m->payload.angle_sample.raw_angle_count);
            ByteOrder_WriteLE32S(p + 20U, m->payload.angle_sample.joint_angle_urad);
            ByteOrder_WriteLE32(p + 24U, m->payload.angle_sample.sample_age_us);
            break;

        case FP_STRAIN_SAMPLE:
            p[8] = m->payload.strain_sample.channel;
            p[9] = m->payload.strain_sample.valid_bits;
            ByteOrder_WriteLE16(p + 10U, m->payload.strain_sample.calibration_revision);
            ByteOrder_WriteLE32(p + 12U, m->payload.strain_sample.sample_time_us);
            ByteOrder_WriteLE32S(p + 16U, m->payload.strain_sample.raw_adc_count);
            ByteOrder_WriteLE32S(p + 20U, m->payload.strain_sample.strain_nstrain);
            ByteOrder_WriteLE32S(p + 24U, m->payload.strain_sample.calibrated_value);
            ByteOrder_WriteLE16S(p + 28U, m->payload.strain_sample.temperature_cdegC);
            ByteOrder_WriteLE16(p + 30U, m->payload.strain_sample.status_bits);
            ByteOrder_WriteLE32(p + 32U, m->payload.strain_sample.sample_age_us);
            break;

        case FP_TACTILE_BLOCK:
            p[8] = m->payload.tactile_block.array_channel;
            p[9] = m->payload.tactile_block.format;
            ByteOrder_WriteLE16(p + 10U, m->payload.tactile_block.frame_index);
            ByteOrder_WriteLE32(p + 12U, m->payload.tactile_block.sample_time_us);
            ByteOrder_WriteLE16(p + 16U, m->payload.tactile_block.start_element);
            p[18] = m->payload.tactile_block.count;
            p[19] = m->payload.tactile_block.block_flags;
            ByteOrder_WriteLE32(p + 20U, m->payload.tactile_block.valid_mask);
            for (unsigned int i = 0U; i < FP_TACTILE_MAX_SAMPLES; ++i)
            {
                ByteOrder_WriteLE16(p + 24U + (2U * i), m->payload.tactile_block.samples_mN[i]);
            }
            break;

        case FP_READ_REQ:
            ByteOrder_WriteLE16(p + 8U, m->payload.read_req.index);
            p[10] = m->payload.read_req.subindex;
            break;

        case FP_WRITE_REQ:
            ByteOrder_WriteLE16(p + 8U, m->payload.write_req.index);
            p[10] = m->payload.write_req.subindex;
            p[11] = m->payload.write_req.data_type;
            p[12] = m->payload.write_req.data_len;
            memcpy(p + 16U, m->payload.write_req.value, FP_VALUE_MAX_LEN);
            break;

        case FP_OBJECT_RESP:
            ByteOrder_WriteLE16(p + 8U, m->payload.object_resp.index);
            p[10] = m->payload.object_resp.subindex;
            p[11] = m->payload.object_resp.result;
            p[12] = m->payload.object_resp.data_type;
            p[13] = m->payload.object_resp.data_len;
            memcpy(p + 16U, m->payload.object_resp.value, FP_VALUE_MAX_LEN);
            break;

        case FP_EXEC_REQ:
            ByteOrder_WriteLE16(p + 8U, m->payload.exec_req.index);
            p[10] = m->payload.exec_req.subindex;
            ByteOrder_WriteLE32(p + 12U, m->payload.exec_req.argument);
            break;

        case FP_EXEC_RESULT:
            ByteOrder_WriteLE16(p + 8U, m->payload.exec_result.index);
            p[10] = m->payload.exec_result.subindex;
            p[11] = m->payload.exec_result.result;
            ByteOrder_WriteLE32(p + 12U, m->payload.exec_result.operation_id);
            ByteOrder_WriteLE16(p + 16U, m->payload.exec_result.detail);
            ByteOrder_WriteLE16(p + 18U, m->payload.exec_result.progress_permille);
            break;

        default:
            break;
    }
}

void fp_payload_decode(fp_message_t *m, const uint8_t *p)
{
    switch (m->type)
    {
        case FP_STOP_LATCH:
            m->payload.stop_latch.stop_code = p[8];
            m->payload.stop_latch.reason    = p[9];
            break;

        case FP_FAULT_EVENT:
            m->payload.fault_event.fault_bits    = ByteOrder_ReadLE32(p + 8U);
            m->payload.fault_event.event_time_us = ByteOrder_ReadLE32(p + 12U);
            m->payload.fault_event.state         = p[16];
            m->payload.fault_event.channel       = p[17];
            m->payload.fault_event.detail        = ByteOrder_ReadLE16(p + 18U);
            break;

        case FP_STOP_STATUS:
            m->payload.stop_status.state          = p[8];
            m->payload.stop_status.reason         = p[9];
            m->payload.stop_status.stop_sequence  = ByteOrder_ReadLE16(p + 10U);
            m->payload.stop_status.sample_time_us = ByteOrder_ReadLE32(p + 12U);
            break;

        case FP_SETPOINT:
            m->payload.setpoint.motor_channel         = p[8];
            m->payload.setpoint.mode                  = p[9];
            m->payload.setpoint.validity_ms           = ByteOrder_ReadLE16(p + 10U);
            m->payload.setpoint.position_urad         = ByteOrder_ReadLE32S(p + 12U);
            m->payload.setpoint.velocity_urad_s       = ByteOrder_ReadLE32S(p + 16U);
            m->payload.setpoint.effort                = ByteOrder_ReadLE32S(p + 20U);
            m->payload.setpoint.effort_limit          = ByteOrder_ReadLE32(p + 24U);
            m->payload.setpoint.velocity_limit_urad_s = ByteOrder_ReadLE32(p + 28U);
            break;

        case FP_MOTOR_FEEDBACK:
            m->payload.motor_feedback.motor_channel           = p[8];
            m->payload.motor_feedback.state                   = p[9];
            m->payload.motor_feedback.valid_bits              = ByteOrder_ReadLE16(p + 10U);
            m->payload.motor_feedback.sample_time_us          = ByteOrder_ReadLE32(p + 12U);
            m->payload.motor_feedback.position_urad           = ByteOrder_ReadLE32S(p + 16U);
            m->payload.motor_feedback.velocity_urad_s         = ByteOrder_ReadLE32S(p + 20U);
            m->payload.motor_feedback.current_mA              = ByteOrder_ReadLE32S(p + 24U);
            m->payload.motor_feedback.torque_uNm              = ByteOrder_ReadLE32S(p + 28U);
            m->payload.motor_feedback.temperature_cdegC       = ByteOrder_ReadLE16S(p + 32U);
            m->payload.motor_feedback.last_applied_sequence   = ByteOrder_ReadLE16(p + 34U);
            m->payload.motor_feedback.fault_bits              = ByteOrder_ReadLE32(p + 36U);
            m->payload.motor_feedback.sample_age_us           = ByteOrder_ReadLE32(p + 40U);
            m->payload.motor_feedback.rejected_setpoint_count = ByteOrder_ReadLE16(p + 44U);
            m->payload.motor_feedback.skipped_setpoint_count  = ByteOrder_ReadLE16(p + 46U);
            break;

        case FP_HEARTBEAT:
            m->payload.heartbeat.state        = p[8];
            m->payload.heartbeat.health       = p[9];
            m->payload.heartbeat.uptime_ms    = ByteOrder_ReadLE32(p + 12U);
            m->payload.heartbeat.boot_counter = ByteOrder_ReadLE32(p + 16U);
            m->payload.heartbeat.fault_bits   = ByteOrder_ReadLE32(p + 20U);
            break;

        case FP_DEVICE_INFO_REQ:
            break;

        case FP_DEVICE_INFO_RESP:
            m->payload.device_info_resp.protocol_minor      = p[8];
            m->payload.device_info_resp.hardware_revision   = p[9];
            memcpy(m->payload.device_info_resp.firmware_version, p + 12U, 4U);
            memcpy(m->payload.device_info_resp.device_uid, p + 16U, 16U);
            m->payload.device_info_resp.capabilities        = ByteOrder_ReadLE32(p + 32U);
            m->payload.device_info_resp.max_setpoint_hz     = ByteOrder_ReadLE16(p + 36U);
            m->payload.device_info_resp.motor_count         = p[38];
            m->payload.device_info_resp.angle_count         = p[39];
            m->payload.device_info_resp.strain_count        = p[40];
            m->payload.device_info_resp.tactile_array_count = p[41];
            m->payload.device_info_resp.boot_counter        = ByteOrder_ReadLE32(p + 44U);
            break;

        case FP_SESSION_OPEN:
            m->payload.session_open.boot_counter = ByteOrder_ReadLE32(p + 8U);
            m->payload.session_open.nonce        = ByteOrder_ReadLE32(p + 12U);
            break;

        case FP_SESSION_RESP:
            m->payload.session_resp.result = p[8];
            m->payload.session_resp.nonce  = ByteOrder_ReadLE32(p + 12U);
            break;

        case FP_STATE_COMMAND:
            m->payload.state_command.operation     = p[8];
            m->payload.state_command.motor_channel = p[9];
            break;

        case FP_COMMAND_RESULT:
            m->payload.command_result.operation     = p[8];
            m->payload.command_result.channel       = p[9];
            m->payload.command_result.result        = p[10];
            m->payload.command_result.state         = p[11];
            m->payload.command_result.detail        = ByteOrder_ReadLE16(p + 12U);
            m->payload.command_result.board_time_us = ByteOrder_ReadLE32(p + 16U);
            break;

        case FP_ANGLE_SAMPLE:
            m->payload.angle_sample.channel              = p[8];
            m->payload.angle_sample.valid_bits           = p[9];
            m->payload.angle_sample.calibration_revision = ByteOrder_ReadLE16(p + 10U);
            m->payload.angle_sample.sample_time_us       = ByteOrder_ReadLE32(p + 12U);
            m->payload.angle_sample.raw_angle_count      = ByteOrder_ReadLE32(p + 16U);
            m->payload.angle_sample.joint_angle_urad     = ByteOrder_ReadLE32S(p + 20U);
            m->payload.angle_sample.sample_age_us        = ByteOrder_ReadLE32(p + 24U);
            break;

        case FP_STRAIN_SAMPLE:
            m->payload.strain_sample.channel              = p[8];
            m->payload.strain_sample.valid_bits           = p[9];
            m->payload.strain_sample.calibration_revision = ByteOrder_ReadLE16(p + 10U);
            m->payload.strain_sample.sample_time_us       = ByteOrder_ReadLE32(p + 12U);
            m->payload.strain_sample.raw_adc_count        = ByteOrder_ReadLE32S(p + 16U);
            m->payload.strain_sample.strain_nstrain       = ByteOrder_ReadLE32S(p + 20U);
            m->payload.strain_sample.calibrated_value     = ByteOrder_ReadLE32S(p + 24U);
            m->payload.strain_sample.temperature_cdegC    = ByteOrder_ReadLE16S(p + 28U);
            m->payload.strain_sample.status_bits          = ByteOrder_ReadLE16(p + 30U);
            m->payload.strain_sample.sample_age_us        = ByteOrder_ReadLE32(p + 32U);
            break;

        case FP_TACTILE_BLOCK:
            m->payload.tactile_block.array_channel  = p[8];
            m->payload.tactile_block.format         = p[9];
            m->payload.tactile_block.frame_index    = ByteOrder_ReadLE16(p + 10U);
            m->payload.tactile_block.sample_time_us = ByteOrder_ReadLE32(p + 12U);
            m->payload.tactile_block.start_element  = ByteOrder_ReadLE16(p + 16U);
            m->payload.tactile_block.count          = p[18];
            m->payload.tactile_block.block_flags    = p[19];
            m->payload.tactile_block.valid_mask     = ByteOrder_ReadLE32(p + 20U);
            for (unsigned int i = 0U; i < FP_TACTILE_MAX_SAMPLES; ++i)
            {
                m->payload.tactile_block.samples_mN[i] = ByteOrder_ReadLE16(p + 24U + (2U * i));
            }
            break;

        case FP_READ_REQ:
            m->payload.read_req.index    = ByteOrder_ReadLE16(p + 8U);
            m->payload.read_req.subindex = p[10];
            break;

        case FP_WRITE_REQ:
            m->payload.write_req.index     = ByteOrder_ReadLE16(p + 8U);
            m->payload.write_req.subindex  = p[10];
            m->payload.write_req.data_type = p[11];
            m->payload.write_req.data_len  = p[12];
            memcpy(m->payload.write_req.value, p + 16U, FP_VALUE_MAX_LEN);
            break;

        case FP_OBJECT_RESP:
            m->payload.object_resp.index     = ByteOrder_ReadLE16(p + 8U);
            m->payload.object_resp.subindex  = p[10];
            m->payload.object_resp.result    = p[11];
            m->payload.object_resp.data_type = p[12];
            m->payload.object_resp.data_len  = p[13];
            memcpy(m->payload.object_resp.value, p + 16U, FP_VALUE_MAX_LEN);
            break;

        case FP_EXEC_REQ:
            m->payload.exec_req.index    = ByteOrder_ReadLE16(p + 8U);
            m->payload.exec_req.subindex = p[10];
            m->payload.exec_req.argument = ByteOrder_ReadLE32(p + 12U);
            break;

        case FP_EXEC_RESULT:
            m->payload.exec_result.index             = ByteOrder_ReadLE16(p + 8U);
            m->payload.exec_result.subindex          = p[10];
            m->payload.exec_result.result            = p[11];
            m->payload.exec_result.operation_id      = ByteOrder_ReadLE32(p + 12U);
            m->payload.exec_result.detail            = ByteOrder_ReadLE16(p + 16U);
            m->payload.exec_result.progress_permille = ByteOrder_ReadLE16(p + 18U);
            break;

        default:
            break;
    }
}
