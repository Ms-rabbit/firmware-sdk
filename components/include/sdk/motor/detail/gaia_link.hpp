/*!
    \file       gaia_link.hpp
    \brief      Gaia 帧传输链路层（组合无 OS plat::uart_bus 与通用 TxScheduler<20>）
*/
#pragma once

#include "plat/bus/uart_bus.h"
#include "sdk/motor/detail/gaia_device.hpp"
#include "sdk/motor/detail/gaia_protocol.hpp"
#include "sdk/motor/motor_types.hpp"
#include "sdk/motor/tx_scheduler.hpp"
#include <array>
#include <cstdint>

namespace sdk::motor {

/*! \brief 启动一次性帧间延时定时器（如 400us），支持 void *ctx 以实现多电机实例复用 */
using DelayStartFn = void (*)(void* ctx);

namespace detail {

class GaiaLink final {
public:
    using Scheduler = TxScheduler<gaia_protocol::kFrameLen, 16U>;

    GaiaLink(UartBus_t&   bus,
             DelayStartFn start_delay = nullptr,
             void*        delay_ctx   = nullptr,
             uint8_t      dev_id      = 1U) noexcept;
    ~GaiaLink() = default;

    GaiaLink(const GaiaLink&)            = delete;
    GaiaLink& operator=(const GaiaLink&) = delete;

    bool init() noexcept;
    void poll(uint32_t now_ms, GaiaDevice& dev) noexcept;

    SendResult sendTarget(const Command& cmd) noexcept;
    SendResult sendEnable() noexcept;
    SendResult sendStop() noexcept;
    SendResult enableTargetTx(uint32_t generation) noexcept;
    void       clearBlock() noexcept;

    SendResult sendConfigRead(uint8_t index) noexcept;
    SendResult sendConfigWrite16(uint8_t index, uint16_t value_q15) noexcept;

    void  setPositionSpeedRpm(float rpm) noexcept;
    float positionSpeedRpm() const noexcept { return pos_speed_rpm_; }

    bool     enableDelivered() const noexcept;
    bool     stopDelivered() const noexcept;
    uint32_t enableWireMs() const noexcept { return enable_wire_ms_; }
    uint32_t stopWireMs() const noexcept   { return stop_wire_ms_; }

    bool             isBlocked() const noexcept     { return scheduler_.isBlocked(); }
    uint32_t         crcErrorCount() const noexcept { return crc_err_count_; }
    uint32_t         txBusyCount() const noexcept   { return tx_busy_count_; }
    const Scheduler& scheduler() const noexcept     { return scheduler_; }

    static void onTxCompleteStatic(void* ctx) noexcept;
    void        onTxComplete() noexcept;
    void        onDelayTimerElapsed() noexcept;

private:
    enum class InFlight : uint8_t { None = 0U, Enable, Stop };

    void     kickNext() noexcept;
    InFlight classifyFrame(const uint8_t frame[gaia_protocol::kFrameLen]) const noexcept;

    UartBus_t&         bus_;
    const DelayStartFn start_delay_;
    void* const        delay_ctx_;
    const uint8_t      dev_id_;

    Scheduler scheduler_{};

    std::array<uint8_t, 128> rx_accum_{};
    uint16_t                 rx_accum_len_{0U};
    uint32_t                 crc_err_count_{0U};

    uint32_t now_ms_{0U};
    uint32_t tx_seq_{0U};
    uint32_t tx_busy_count_{0U};
    bool     tx_busy_{false};
    bool     gap_done_{true};
    bool     has_pending_{false};
    uint8_t  pending_frame_[gaia_protocol::kFrameLen]{};
    uint16_t pending_len_{0U};

    uint32_t enable_completed_{0U};
    uint32_t enable_wire_ms_{0U};
    uint32_t enable_baseline_{0U};
    uint32_t stop_completed_{0U};
    uint32_t stop_wire_ms_{0U};
    uint32_t stop_baseline_{0U};
    InFlight in_flight_{InFlight::None};
    float    pos_speed_rpm_{gaia_protocol::kDefaultPosSpeedRpm};
};

} // namespace detail
} // namespace sdk::motor
