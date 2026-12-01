/*!
    \file       test_finger_protocol_c.c
    \brief      纯 C11 (-pedantic-errors) 严格兼容校验：sdk::finger_protocol
*/
#include "sdk/protocol/finger_protocol.h"
#include <stdio.h>
#include <string.h>

#define C_CHECK(expr)                                                               \
    do {                                                                            \
        if (!(expr)) {                                                              \
            fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #expr);        \
            return 1;                                                               \
        }                                                                           \
    } while (0)

int main(void)
{
    uint32_t raw_id = 0U;
    const fp_id_t id_in = {2U, 1U, FP_NODE_HOST, 3U, 1U};
    C_CHECK(fp_id_encode(&id_in, &raw_id) == FP_OK);

    fp_id_t id_out;
    C_CHECK(fp_id_decode(raw_id, &id_out) == FP_OK);
    C_CHECK(id_out.destination == 3U);

    uint8_t dlc = 0U;
    uint8_t len = 0U;
    C_CHECK(fp_len_to_dlc(32U, &dlc) == FP_OK);
    C_CHECK(dlc == 13U);
    C_CHECK(fp_dlc_to_len(dlc, &len) == FP_OK);
    C_CHECK(len == 32U);

    fp_message_t tx;
    memset(&tx, 0, sizeof(tx));
    tx.type                                = FP_SETPOINT;
    tx.id                                  = id_in;
    tx.flags                               = FP_FLAG_NONE;
    tx.sequence                            = 7U;
    tx.session_id                          = 0xAABBCCDDU;
    tx.payload.setpoint.motor_channel      = 0U;
    tx.payload.setpoint.mode               = (uint8_t)FP_MODE_POSITION;
    tx.payload.setpoint.validity_ms        = 100U;
    tx.payload.setpoint.position_urad      = -150000;
    tx.payload.setpoint.effort_limit       = 500U;
    tx.payload.setpoint.velocity_limit_urad_s = 100000U;

    fp_frame_t frame;
    C_CHECK(fp_encode(&tx, &frame) == FP_OK);

    fp_message_t rx;
    fp_rx_info_t info;
    C_CHECK(fp_decode(&frame, 3U, &rx, &info) == FP_OK);
    C_CHECK(rx.type == FP_SETPOINT);
    C_CHECK(rx.payload.setpoint.position_urad == -150000);
    C_CHECK(info.session_id == 0xAABBCCDDU);

    puts("PASS: test_finger_protocol_c (strict C11)");
    return 0;
}
