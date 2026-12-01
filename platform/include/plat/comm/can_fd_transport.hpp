/*!
    \file       can_fd_transport.hpp
    \brief      CAN / CAN-FD 传输适配层 (C++17, 桥接通用 CommHub 与纯 C11 plat::can_bus)
*/
#pragma once

#include "plat/bus/can_bus.h"
#include "plat/comm/comm_hub.hpp"
#include <cstddef>
#include <cstdint>

namespace plat::comm {

/*! \brief CAN 物理帧标志位定义（解释 CAN 链路下 Frame::flags 的低 3 位） */
namespace CanFrameFlag {
constexpr uint8_t Ext      = 1U << 0; /*!< 29-bit 扩展 ID */
constexpr uint8_t Fd       = 1U << 1; /*!< CAN-FD 格式 */
constexpr uint8_t Brs      = 1U << 2; /*!< 数据段可变速率加速 */
constexpr uint8_t FdExtBrs = Ext | Fd | Brs;
} // namespace CanFrameFlag

/*! \brief 物理发送策略表项（由 TxSlot::policy 下标索引） */
struct CanTxPolicy {
    uint16_t timeout_ms{100U};
    bool     droppable{false};
    uint8_t  wire_flags{CanFrameFlag::FdExtBrs};
};

class CanFdTransport final : public ITransport {
public:
    CanFdTransport(const CanHwOps_t&  hw_ops,
                   void*              hw_ctx       = nullptr,
                   const CanTxPolicy* policies     = nullptr,
                   std::size_t        policy_count = 0U) noexcept
        : can_cfg_{&hw_ops, hw_ctx},
          policies_(policies),
          policy_count_(policy_count)
    {
    }

    CanFdTransport(const CanFdTransport&)            = delete;
    CanFdTransport& operator=(const CanFdTransport&) = delete;

    bool          init() noexcept;
    CanBus_Edge_t service(uint32_t now_ms);
    void          cancelDroppableTx() noexcept;

    bool    popRx(Frame& out_frame) override;
    uint8_t txFreeSlots() const override;
    bool    pushTx(const Frame& frame,
                   uint8_t      policy_id,
                   ITxChannel*  source,
                   uint32_t     now_ms) override;

    const CanBus_Stats_t& stats() const noexcept { return can_bus_.stats; }

    static uint8_t lenToDlc(uint8_t len) noexcept;

private:
    CanBus_Config_t    can_cfg_{};
    CanBus_t           can_bus_{};
    const CanTxPolicy* policies_{nullptr};
    std::size_t        policy_count_{0U};
    ITxChannel*        inflight_source_{nullptr};
    bool               inflight_droppable_{false};
};

} // namespace plat::comm
