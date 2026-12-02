/*!
    \file       fake_ma600_hw.hpp
    \brief      零全局状态的 MPS MA600 SPI 芯片行为仿真器（供 PC 单元测试使用）
*/
#pragma once

#include "sdk/encoder/ma600.hpp"
#include <array>
#include <cstdint>

namespace test {

class FakeMa600Hw final {
public:
    enum class PendingOp : uint8_t {
        None = 0U,
        ReadRegResponse,
        WriteRegPayload,
        WriteRegEcho,
        StoreBlock0Confirm
    };

    bool                    init_ok{true};
    bool                    fail_next_transfer{false};
    bool                    cs_high{true};
    uint32_t                total_delay_us{0U};
    uint32_t                store_block0_count{0U};
    uint16_t                physical_angle_lsb{12345U};
    uint16_t                ftm_90deg_angle_lsb{16384U};
    std::array<uint8_t, 32> regs{};

    PendingOp pending{PendingOp::None};
    uint8_t   pending_reg{0U};
    uint8_t   pending_echo{0U};

    bool      dma_busy{false};
    uint16_t* dma_rx_buf{nullptr};
    uint16_t  dma_count{0U};

    FakeMa600Hw()
    {
        regs[sdk::encoder::ma600_reg::kPid]      = sdk::encoder::ma600_reg::kExpectedPid;
        regs[sdk::encoder::ma600_reg::kRegmapId] = 0x05U;
        regs[sdk::encoder::ma600_reg::kCtrlDiag] = 0x80U; /* 默认置 MTSP=1，检验 FTM 是否误清高位 */
    }

    uint16_t currentOutputAngle() const
    {
        const uint8_t ctrl28 = regs[sdk::encoder::ma600_reg::kCtrlDiag];
        if ((ctrl28 & sdk::encoder::ma600_reg::kCtrl28FtmMask) ==
            sdk::encoder::ma600_reg::kCtrl28Ftm90Deg)
        {
            return ftm_90deg_angle_lsb;
        }
        return physical_angle_lsb;
    }

    void completeDma(uint16_t angle_lsb)
    {
        if (dma_busy && (dma_rx_buf != nullptr) && (dma_count >= 1U))
        {
            dma_rx_buf[0] = angle_lsb;
        }
        dma_busy = false;
    }

    static bool opInit(void* ctx)
    {
        return static_cast<FakeMa600Hw*>(ctx)->init_ok;
    }

    static void opSetCs(void* ctx, bool is_high)
    {
        static_cast<FakeMa600Hw*>(ctx)->cs_high = is_high;
    }

    static void opDelayUs(void* ctx, uint32_t us)
    {
        static_cast<FakeMa600Hw*>(ctx)->total_delay_us += us;
    }

    static bool opTransferU16(void* ctx, uint16_t tx_val, uint16_t* p_rx_val)
    {
        auto* self = static_cast<FakeMa600Hw*>(ctx);
        if (self->fail_next_transfer)
        {
            self->fail_next_transfer = false;
            return false;
        }

        uint16_t rx = self->currentOutputAngle();

        switch (self->pending)
        {
            case PendingOp::ReadRegResponse:
                rx            = (self->pending_reg < self->regs.size()) ? self->regs[self->pending_reg] : 0U;
                self->pending = PendingOp::None;
                break;

            case PendingOp::WriteRegPayload:
            {
                const uint8_t addr = static_cast<uint8_t>((tx_val >> 8U) & 0xFFU);
                const uint8_t val  = static_cast<uint8_t>(tx_val & 0xFFU);
                if (addr < self->regs.size())
                {
                    self->regs[addr] = val;
                }
                self->pending_echo = val;
                self->pending      = PendingOp::WriteRegEcho;
                rx                 = 0U;
                break;
            }

            case PendingOp::WriteRegEcho:
                rx            = self->pending_echo;
                self->pending = PendingOp::None;
                break;

            case PendingOp::StoreBlock0Confirm:
                if (tx_val == 0xEA00U)
                {
                    self->store_block0_count++;
                }
                rx            = 0U;
                self->pending = PendingOp::None;
                break;

            case PendingOp::None:
            default:
                if (tx_val == 0x0000U)
                {
                    rx = self->currentOutputAngle();
                }
                else if ((tx_val & 0xFF00U) == 0xD200U)
                {
                    self->pending_reg = static_cast<uint8_t>(tx_val & 0x00FFU);
                    self->pending     = PendingOp::ReadRegResponse;
                }
                else if (tx_val == 0xEA54U)
                {
                    self->pending = PendingOp::WriteRegPayload;
                }
                else if (tx_val == 0xEA55U)
                {
                    self->pending = PendingOp::StoreBlock0Confirm;
                }
                break;
        }

        if (p_rx_val != nullptr)
        {
            *p_rx_val = rx;
        }
        return true;
    }

    static bool opStartDma(void* ctx, const uint16_t* /*p_tx_buf*/, uint16_t* p_rx_buf, uint16_t count)
    {
        auto* self = static_cast<FakeMa600Hw*>(ctx);
        if (self->dma_busy || (p_rx_buf == nullptr) || (count == 0U))
        {
            return false;
        }
        self->cs_high    = false;
        self->dma_busy   = true;
        self->dma_rx_buf = p_rx_buf;
        self->dma_count  = count;
        return true;
    }

    static bool opIsDmaBusy(void* ctx)
    {
        return static_cast<FakeMa600Hw*>(ctx)->dma_busy;
    }

    static constexpr Ma600HwOps_t kOps = {
        &FakeMa600Hw::opInit,
        &FakeMa600Hw::opSetCs,
        &FakeMa600Hw::opDelayUs,
        &FakeMa600Hw::opTransferU16,
        &FakeMa600Hw::opStartDma,
        &FakeMa600Hw::opIsDmaBusy,
    };
};

} // namespace test
