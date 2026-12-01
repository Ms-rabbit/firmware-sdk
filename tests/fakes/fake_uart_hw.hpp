/*!
    \file       fake_uart_hw.hpp
    \brief      零全局状态的内存 UART DMA 硬件控制器仿真器
*/
#pragma once

#include "plat/bus/uart_bus_hw.h"
#include <cstdint>
#include <cstring>
#include <vector>

namespace test {

class FakeUartHw final {
public:
    uint8_t*             dma_rx_buf{nullptr};
    uint16_t             dma_rx_size{0U};
    uint16_t             dma_rx_cursor{0U};
    bool                 wire_tx_complete{true};
    bool                 fail_start_rx{false};
    bool                 fail_start_tx{false};
    std::vector<uint8_t> last_tx_bytes{};
    uint32_t             tx_start_calls{0U};

    /* 模拟外设 DMA 往循环接收缓冲区写入一段字节并推进游标 */
    void injectDmaRx(const uint8_t* data, uint16_t len)
    {
        if ((dma_rx_buf == nullptr) || (dma_rx_size == 0U))
        {
            return;
        }
        for (uint16_t i = 0U; i < len; ++i)
        {
            dma_rx_buf[dma_rx_cursor] = data[i];
            dma_rx_cursor             = static_cast<uint16_t>((dma_rx_cursor + 1U) % dma_rx_size);
        }
    }

    static bool opStartRxDma(void* ctx, uint8_t* rx_dma_buf, uint16_t rx_buf_size)
    {
        auto* self = static_cast<FakeUartHw*>(ctx);
        if (self->fail_start_rx)
        {
            return false;
        }
        self->dma_rx_buf    = rx_dma_buf;
        self->dma_rx_size   = rx_buf_size;
        self->dma_rx_cursor = 0U;
        return true;
    }

    static bool opStartTxDma(void* ctx, const uint8_t* tx_data, uint16_t len)
    {
        auto* self = static_cast<FakeUartHw*>(ctx);
        if (self->fail_start_tx)
        {
            return false;
        }
        self->tx_start_calls++;
        self->last_tx_bytes.assign(tx_data, tx_data + len);
        return true;
    }

    static bool opIsWireTxComplete(void* ctx)
    {
        return static_cast<FakeUartHw*>(ctx)->wire_tx_complete;
    }

    static uint16_t opGetRxDmaCursor(void* ctx)
    {
        return static_cast<FakeUartHw*>(ctx)->dma_rx_cursor;
    }

    static constexpr UartHwOps_t kOps = {
        &FakeUartHw::opStartRxDma,
        &FakeUartHw::opStartTxDma,
        &FakeUartHw::opIsWireTxComplete,
        &FakeUartHw::opGetRxDmaCursor,
    };
};

} // namespace test
