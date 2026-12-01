/*!
    \file       comm_hub.cpp
    \brief      通用表驱动帧路由与优先级发送中心实现 (C++17)
*/
#include "plat/comm/comm_hub.hpp"

namespace plat::comm {

void CommHub::dispatchRx(const Frame& frame, uint32_t now_ms)
{
    if (rx_routes_ == nullptr)
    {
        return;
    }

    for (std::size_t i = 0U; i < rx_count_; ++i)
    {
        const RxRoute& route = rx_routes_[i];
        if ((frame.id & route.id_mask) != route.id_match)
        {
            continue;
        }
        if (((route.allowed_modes & mode_) != 0U) && (route.handler != nullptr))
        {
            route.handler->onRx(frame, now_ms);
        }
        return;
    }
}

void CommHub::stepRx(uint32_t now_ms)
{
    Frame frame{};
    for (uint8_t n = 0U; (n < max_rx_per_step_) && transport_.popRx(frame); ++n)
    {
        dispatchRx(frame, now_ms);
    }
}

void CommHub::stepTx(uint32_t now_ms)
{
    if (tx_slots_ == nullptr)
    {
        return;
    }

    for (std::size_t i = 0U; i < tx_count_; ++i)
    {
        const TxSlot& slot = tx_slots_[i];
        if (((slot.allowed_modes & mode_) == 0U) || (slot.channel == nullptr))
        {
            continue;
        }

        for (uint8_t n = 0U;
             (n < slot.max_per_step) && (transport_.txFreeSlots() > slot.min_free_slots);
             ++n)
        {
            Frame frame{};
            if (!slot.channel->pollTx(now_ms, frame))
            {
                break;
            }
            if (!transport_.pushTx(frame, slot.policy, slot.channel, now_ms))
            {
                slot.channel->onTxDone(false);
                break;
            }
        }
    }
}

} // namespace plat::comm
