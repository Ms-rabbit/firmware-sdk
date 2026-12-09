/*!
    \file       can_fd_transport.cpp
    \brief      CAN / CAN-FD 传输适配层实现 (C++17)
*/
#include "plat/comm/can_fd_transport.hpp"
#include <cstring>

namespace plat::comm {

bool CanFdTransport::init() noexcept {
    inflight_source_ = nullptr;
    inflight_droppable_ = false;
    return CanBus_Init(&can_bus_, &can_cfg_);
}

CanBus_Edge_t CanFdTransport::service(uint32_t now_ms) {
    const CanBus_StepResult_t res = CanBus_Step(&can_bus_, now_ms);
    if (res.tx != CAN_BUS_TX_EVENT_NONE) {
        ITxChannel *const ch = inflight_source_;
        inflight_source_ = nullptr;
        inflight_droppable_ = false;
        if (ch != nullptr) {
            ch->onTxDone(res.tx == CAN_BUS_TX_EVENT_SENT);
        }
    }
    return res.bus;
}

void CanFdTransport::cancelDroppableTx() noexcept {
    if (inflight_droppable_) {
        CanBus_AbortTx(&can_bus_);
    }
}

bool CanFdTransport::popRx(Frame &out_frame) {
    CanBusFrame_t raw{};
    if (!CanBus_PollRx(&can_bus_, &raw)) {
        return false;
    }

    out_frame.id = raw.id;
    out_frame.len = (raw.len <= Frame::kMaxData) ? raw.len : Frame::kMaxData;
    out_frame.flags = static_cast<uint8_t>(((raw.ext != 0U) ? CanFrameFlag::Ext : 0U) |
                                           ((raw.fdf != 0U) ? CanFrameFlag::Fd : 0U) |
                                           ((raw.brs != 0U) ? CanFrameFlag::Brs : 0U));
    if (out_frame.len > 0U) {
        std::memcpy(out_frame.data, raw.data, out_frame.len);
    }
    return true;
}

uint8_t CanFdTransport::txFreeSlots() const {
    return CanBus_IsTxBusy(&can_bus_) ? 0U : 1U;
}

bool CanFdTransport::pushTx(const Frame &frame, uint8_t policy_id, ITxChannel *source,
                            uint32_t now_ms) {
    const CanTxPolicy policy = ((policies_ != nullptr) && (policy_id < policy_count_))
                                   ? policies_[policy_id]
                                   : CanTxPolicy{};

    CanBusFrame_t raw{};
    raw.id = frame.id;
    raw.len = (frame.len <= PLAT_CAN_BUS_MAX_DATA) ? frame.len : PLAT_CAN_BUS_MAX_DATA;
    raw.dlc = lenToDlc(raw.len);
    raw.ext = ((policy.wire_flags & CanFrameFlag::Ext) != 0U) ? 1U : 0U;
    raw.fdf = ((policy.wire_flags & CanFrameFlag::Fd) != 0U) ? 1U : 0U;
    raw.brs = ((policy.wire_flags & CanFrameFlag::Brs) != 0U) ? 1U : 0U;
    if (raw.len > 0U) {
        std::memcpy(raw.data, frame.data, raw.len);
    }

    if (!CanBus_SubmitTx(&can_bus_, &raw, now_ms, policy.timeout_ms)) {
        return false;
    }
    inflight_source_ = source;
    inflight_droppable_ = policy.droppable;
    return true;
}

uint8_t CanFdTransport::lenToDlc(uint8_t len) noexcept {
    if (len <= 8U) {
        return len;
    }
    if (len <= 12U) {
        return 9U;
    }
    if (len <= 16U) {
        return 10U;
    }
    if (len <= 20U) {
        return 11U;
    }
    if (len <= 24U) {
        return 12U;
    }
    if (len <= 32U) {
        return 13U;
    }
    if (len <= 48U) {
        return 14U;
    }
    return 15U;
}

}  // namespace plat::comm
