/*!
    \file       gaia_motor_driver.hpp
    \brief      Gaia 微型伺服电机驱动门面（实现 IMotorDriver，零库内全局实例、零台架业务硬编码）
*/
#pragma once

#include "sdk/motor/detail/gaia_device.hpp"
#include "sdk/motor/detail/gaia_handshake.hpp"
#include "sdk/motor/detail/gaia_link.hpp"
#include "sdk/motor/motor_driver.hpp"
#include "sdk/motor/motor_types.hpp"
#include <cstdint>

namespace sdk::motor {

/*! \brief Gaia 常用寄存器索引常量（配合 readRegister / writeRegister 使用） */
namespace gaia_reg {
inline constexpr uint8_t kMode     = detail::gaia_protocol::kRegMode;
inline constexpr uint8_t kInfo4    = detail::gaia_protocol::kRegInfo4;
inline constexpr uint8_t kMaxCur   = detail::gaia_protocol::kRegMaxCur;
inline constexpr uint8_t kInfo6    = detail::gaia_protocol::kRegInfo6;
inline constexpr uint8_t kSpdLimit = detail::gaia_protocol::kRegSpdLimit;
} // namespace gaia_reg

class GaiaMotorDriver final : public IMotorDriver {
public:
    explicit GaiaMotorDriver(UartBus_t&   bus,
                             DelayStartFn start_delay = nullptr,
                             void*        delay_ctx   = nullptr,
                             uint8_t      dev_id      = 1U) noexcept;
    ~GaiaMotorDriver() noexcept override = default;

    GaiaMotorDriver(const GaiaMotorDriver&)            = delete;
    GaiaMotorDriver& operator=(const GaiaMotorDriver&) = delete;
    GaiaMotorDriver(GaiaMotorDriver&&)                 = delete;
    GaiaMotorDriver& operator=(GaiaMotorDriver&&)      = delete;

    /* 1. IMotorDriver 通用契约实现 */
    InitResult   init() noexcept override;
    void         poll(uint32_t now_ms) noexcept override;
    SendResult   submit(const Command& cmd) noexcept override;
    SendResult   enable() noexcept override;
    SendResult   disable() noexcept override;
    SendResult   stop() noexcept override;
    SendResult   clearFault() noexcept override;
    bool         readState(MotorState& out) const noexcept override;
    ControlState controlState() const noexcept override;
    bool         isOnline() const noexcept override;

    /* 2. 诊断与寄存器读写 */
    bool       getInfo(GaiaInfo& out) const noexcept;
    SendResult readRegister(uint8_t index) noexcept;
    SendResult writeRegister(uint8_t index, uint16_t value) noexcept;
    bool       getLastRead(uint8_t& index, uint32_t& value) const noexcept;

    /* 3. 运行策略配置与安全门禁查询 */
    void                    setEnableConfig(const GaiaEnableConfig& cfg) noexcept { cfg_ = cfg; }
    const GaiaEnableConfig& enableConfig() const noexcept                         { return cfg_; }
    void                    setWatchdogMs(uint32_t timeout_ms) noexcept           { watchdog_ms_ = timeout_ms; }
    void                    setPositionSpeedRpm(float rpm) noexcept               { link_.setPositionSpeedRpm(rpm); }
    float                   positionSpeedRpm() const noexcept                     { return link_.positionSpeedRpm(); }

    void requestBootStop() noexcept;
    void fault() noexcept;
    bool isBootStopPending() const noexcept   { return handshake_.isBootStopPending(); }
    bool isDisabledConfirmed() const noexcept { return handshake_.isDisabledConfirmed(); }
    bool hasTouchedLimits() const noexcept    { return handshake_.hasTouchedLimits(); }
    bool isRestoreFailed() const noexcept     { return handshake_.isRestoreFailed(); }
    bool isDisableWaiting() const noexcept    { return handshake_.isDisableWaiting(); }

    /* 4. 板级定时器回调入口与只读诊断 */
    void                    handleDelayTimerElapsed() noexcept;
    const detail::GaiaLink& link() const noexcept { return link_; }

private:
    detail::GaiaLink      link_;
    detail::GaiaDevice    dev_{};
    detail::GaiaHandshake handshake_; /*!< 构造顺序必须在 link_ / dev_ 之后 */
    GaiaEnableConfig      cfg_{};
    uint32_t              watchdog_ms_{50U};
    bool                  initialized_{false};
    uint32_t              now_ms_{0U};
};

} // namespace sdk::motor
