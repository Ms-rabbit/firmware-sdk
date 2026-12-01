/*!
    \file       test_bus_c.c
    \brief      纯 C11 (-pedantic-errors) 严格兼容校验：确保 plat::bus 全量头文件 (can_bus + uart_bus) 零 C++/RTOS 污染
*/
#include "plat/bus/can_bus.h"
#include "plat/bus/uart_bus.h"
#include <stdio.h>
#include <string.h>

#define C_CHECK(expr)                                                               \
    do {                                                                            \
        if (!(expr)) {                                                              \
            fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #expr);        \
            return 1;                                                               \
        }                                                                           \
    } while (0)

/* =========================================================================
 * 1. 极简 C11 Fake UART 硬件表
 * ========================================================================= */
typedef struct {
    uint8_t *rx_buf;
    uint16_t rx_size;
    uint16_t rx_cursor;
} TinyUart_t;

static bool tinyStartRx(void *ctx, uint8_t *buf, uint16_t size)
{
    TinyUart_t *u = (TinyUart_t *)ctx;
    u->rx_buf     = buf;
    u->rx_size    = size;
    u->rx_cursor  = 0U;
    return true;
}

static bool tinyStartTx(void *ctx, const uint8_t *data, uint16_t len)
{
    (void)ctx;
    (void)data;
    return len > 0U;
}

static bool tinyWireComplete(void *ctx)
{
    (void)ctx;
    return true;
}

static uint16_t tinyGetCursor(void *ctx)
{
    return ((TinyUart_t *)ctx)->rx_cursor;
}

static const UartHwOps_t kTinyUartOps = {
    tinyStartRx, tinyStartTx, tinyWireComplete, tinyGetCursor
};

/* =========================================================================
 * 2. 极简 C11 Fake CAN 硬件表
 * ========================================================================= */
typedef struct {
    uint32_t clock_hz;
    uint32_t arm_rx_calls;
    bool     tx_done;
} TinyCan_t;

static uint32_t tinyCanClock(void *ctx) { return ((TinyCan_t *)ctx)->clock_hz; }
static void     tinyCanArmRx(void *ctx) { ((TinyCan_t *)ctx)->arm_rx_calls++; }
static bool     tinyCanPollRx(void *ctx, CanBusFrame_t *out, bool *ov, bool *rm)
{
    (void)ctx;
    (void)out;
    (void)ov;
    (void)rm;
    return false;
}
static void tinyCanSubmitTx(void *ctx, const CanBusFrame_t *f)
{
    (void)f;
    ((TinyCan_t *)ctx)->tx_done = false;
}
static bool tinyCanTxComplete(void *ctx, bool *aborted)
{
    *aborted = false;
    return ((TinyCan_t *)ctx)->tx_done;
}
static void tinyCanAbortTx(void *ctx) { (void)ctx; }
static void tinyCanClearTx(void *ctx) { ((TinyCan_t *)ctx)->tx_done = false; }
static bool tinyCanBusOff(void *ctx)
{
    (void)ctx;
    return false;
}
static void tinyCanErrRegs(void *ctx, uint32_t *st, uint32_t *cnt)
{
    (void)ctx;
    *st  = 0U;
    *cnt = 0U;
}

static const CanHwOps_t kTinyCanOps = {
    tinyCanClock,
    tinyCanArmRx,
    tinyCanPollRx,
    tinyCanSubmitTx,
    tinyCanTxComplete,
    tinyCanAbortTx,
    tinyCanClearTx,
    tinyCanBusOff,
    tinyCanErrRegs
};

int main(void)
{
    /* 1. 验证纯 C11 uart_bus */
    TinyUart_t uart_hw;
    memset(&uart_hw, 0, sizeof(uart_hw));

    UartBus_t uart;
    const UartBus_Config_t uart_cfg = {&kTinyUartOps, &uart_hw, 500000U, true};
    C_CHECK(UartBus_Init(&uart, &uart_cfg) == UART_BUS_OK);
    C_CHECK(UartBus_Start(&uart) == UART_BUS_OK);

    const uint8_t tx_payload[4] = {0xAAU, 0x55U, 0x01U, 0x02U};
    C_CHECK(UartBus_TransmitAsync(&uart, tx_payload, sizeof(tx_payload)) == UART_BUS_OK);
    UartBus_OnTxComplete_ISR(&uart);
    C_CHECK(UartBus_IsTxIdle(&uart));

    memcpy(uart_hw.rx_buf, tx_payload, sizeof(tx_payload));
    uart_hw.rx_cursor = sizeof(tx_payload);
    UartBus_OnRxIdle_ISR(&uart, 1234U);

    uint8_t  rx_out[8] = {0};
    uint32_t rx_ts     = 0U;
    C_CHECK(UartBus_ReadStreamTimed(&uart, rx_out, &rx_ts, sizeof(rx_out)) == 4U);
    C_CHECK(memcmp(rx_out, tx_payload, 4U) == 0);
    C_CHECK(rx_ts == 1234U);

    /* 2. 验证纯 C11 can_bus */
    TinyCan_t can_hw = {80000000U, 0U, false};
    CanBus_t  can;
    const CanBus_Config_t can_cfg = {&kTinyCanOps, &can_hw};
    C_CHECK(CanBus_Init(&can, &can_cfg));
    C_CHECK(can_hw.arm_rx_calls == 1U);

    CanBusFrame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.id  = 0x101U;
    frame.len = 4U;
    frame.dlc = 4U;
    C_CHECK(CanBus_SubmitTx(&can, &frame, 10U, 50U));
    C_CHECK(CanBus_IsTxBusy(&can));
    can_hw.tx_done = true;
    const CanBus_StepResult_t step = CanBus_Step(&can, 15U);
    C_CHECK(step.tx == CAN_BUS_TX_EVENT_SENT);
    C_CHECK(!CanBus_IsTxBusy(&can));

    CanBus_Stats_t can_st;
    CanBus_GetStats(&can, &can_st);
    C_CHECK(can_st.tx_complete_count == 1U);

    puts("PASS: test_bus_c (strict C11)");
    return 0;
}
