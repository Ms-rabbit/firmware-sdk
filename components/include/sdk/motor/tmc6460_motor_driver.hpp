/*!
    \file       tmc6460_motor_driver.hpp
    \brief      TMC6460 BLDC FOC 驱动纯 C++17 多实例实现（实现 IMotorDriver 接口）
    \details    1. 封装 6 字节 SPI 寄存器读写协议、FOC 电流/速度/位置指令换算与生命周期状态机；
                2. 零全局状态、零芯片头文件依赖，可与 sdk::motion::JointActuator 无缝对接。
*/
#pragma once

#include "sdk/motor/motor_driver.hpp"
#include "sdk/motor/tmc6460_hw.h"
#include <cstdint>

namespace sdk::motor {

/*! \brief TMC6460 常用核心寄存器地址（15-bit 地址空间） */
namespace tmc6460_reg {
inline constexpr uint16_t kChipId         = 0x0000U;
inline constexpr uint16_t kMccMotionMode  = 0x0040U;
inline constexpr uint16_t kFocTargetCurr  = 0x0042U;
inline constexpr uint16_t kFocTargetVel   = 0x0044U;
inline constexpr uint16_t kFocTargetPos   = 0x0046U;
inline constexpr uint16_t kFocActualCurr  = 0x0052U;
inline constexpr uint16_t kFocActualVel   = 0x0054U;
inline constexpr uint16_t kFocActualPos   = 0x0056U;
inline constexpr uint16_t kStatusFlags    = 0x0060U;
} // namespace tmc6460_reg

struct Tmc6460Config {
    uint32_t expected_chip_id{0U};       /*!< 非 0 时在 init() 校验芯片 ID */
    int32_t  max_current_ma{1200};       /*!< 最大相电流限幅 (mA RMS) */
    int32_t  max_velocity_urad_s{5000000}; /*!< 最大速度限幅 (urad/s) */
    uint8_t  max_comm_errors{5U};        /*!< 连续通信失败进入 Fault 的阈值 */
};

class Tmc6460MotorDriver final : public IMotorDriver {
public:
    explicit Tmc6460MotorDriver(const Tmc6460HwOps_t& hw_ops,
                                void*                 hw_ctx = nullptr,
                                const Tmc6460Config&  cfg    = Tmc6460Config{}) noexcept
        : hw_(hw_ops),
          ctx_(hw_ctx),
          cfg_(cfg)
    {
    }

    ~Tmc6460MotorDriver() noexcept override = default;

    Tmc6460MotorDriver(const Tmc6460MotorDriver&)            = delete;
    Tmc6460MotorDriver& operator=(const Tmc6460MotorDriver&) = delete;
    Tmc6460MotorDriver(Tmc6460MotorDriver&&)                 = delete;
    Tmc6460MotorDriver& operator=(Tmc6460MotorDriver&&)      = delete;

    /* 1. IMotorDriver 接口 */
    InitResult   init() noexcept override;
    void         poll(uint32_t now_ms) noexcept override;
    SendResult   submit(const Command& cmd) noexcept override;
    SendResult   enable() noexcept override;
    SendResult   disable() noexcept override;
    SendResult   stop() noexcept override;
    SendResult   clearFault() noexcept override;
    bool         readState(MotorState& out) const noexcept override;
    ControlState controlState() const noexcept override { return state_; }
    bool         isOnline() const noexcept override { return initialized_ && state_ != ControlState::Fault; }

    /* 2. 底层寄存器访问原语（6 字节 SPI 帧） */
    bool readRegister(uint16_t addr, uint32_t& out_val) noexcept;
    bool writeRegister(uint16_t addr, uint32_t value) noexcept;

    uint32_t chipId() const noexcept { return chip_id_; }
    uint8_t  commErrorCount() const noexcept { return comm_err_cnt_; }

private:
    void recordCommResult(bool ok) noexcept;

    const Tmc6460HwOps_t& hw_;
    void*                 ctx_{nullptr};
    Tmc6460Config         cfg_{};

    ControlState state_{ControlState::Standby};
    MotorState   motor_state_{};
    uint32_t     chip_id_{0U};
    uint8_t      comm_err_cnt_{0U};
    bool         initialized_{false};
};

} // namespace sdk::motor
