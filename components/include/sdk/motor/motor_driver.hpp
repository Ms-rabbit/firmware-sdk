/*!
    \file       motor_driver.hpp
    \brief      通用电机驱动抽象接口（设备无关，供运动控制层与业务层依赖）
*/
#pragma once

#include "sdk/motor/motor_types.hpp"
#include <cstdint>

namespace sdk::motor {

class IMotorDriver {
public:
    virtual ~IMotorDriver() = default;

    /* 1. 周期服务 */
    virtual InitResult init() noexcept                = 0;
    virtual void       poll(uint32_t now_ms) noexcept = 0;

    /* 2. 运动与生命周期控制 */
    virtual SendResult submit(const Command& cmd) noexcept = 0;
    virtual SendResult enable() noexcept                   = 0;
    virtual SendResult disable() noexcept                  = 0;
    virtual SendResult stop() noexcept                     = 0;
    virtual SendResult clearFault() noexcept               = 0;

    /* 3. 只读状态查询 */
    virtual bool         readState(MotorState& out) const noexcept = 0;
    virtual ControlState controlState() const noexcept             = 0;
    virtual bool         isOnline() const noexcept                 = 0;
};

} // namespace sdk::motor
