/*!
    \file       tmc6460_motor_driver.hpp
    \brief      TMC6460 BLDC FOC 驱动纯 C++17 多实例实现（实现 IMotorDriver 接口）
    \details    1. 封装 6 字节 SPI 寄存器读写协议、可配物理量标度换算、芯片初始化寄存器表与状态故障检测；
                2. 零全局状态、零芯片头文件依赖，可与 sdk::motion::JointActuator 无缝对接。
*/
#pragma once

#include "sdk/motor/motor_driver.hpp"
#include "sdk/motor/tmc6460_hw.h"
#include <cstddef>
#include <cstdint>

namespace sdk::motor {

/*! \brief TMC6460 常用核心寄存器地址（15-bit 地址空间） */
namespace tmc6460_reg {
inline constexpr uint16_t kChipId = 0x0000U;
inline constexpr uint16_t kMccMotionMode = 0x0040U;
inline constexpr uint16_t kFocTargetCurr = 0x0042U;
inline constexpr uint16_t kFocTargetVel = 0x0044U;
inline constexpr uint16_t kFocTargetPos = 0x0046U;
inline constexpr uint16_t kFocActualCurr = 0x0052U;
inline constexpr uint16_t kFocActualVel = 0x0054U;
inline constexpr uint16_t kFocActualPos = 0x0056U;
inline constexpr uint16_t kStatusFlags = 0x0060U;
}  // namespace tmc6460_reg

/*! \brief TMC6460 启动阶段可选寄存器写入项（极对数/编码器/PWM/电流环配置） */
struct Tmc6460RegWrite {
    uint16_t addr{0U};
    uint32_t value{0U};
};

struct Tmc6460Config {
    uint32_t expected_chip_id{0U}; /*!< 非 0 时在 init() 校验芯片 ID */
    int32_t max_current_ma{1200}; /*!< 最大相电流限幅 (mA RMS) */
    int32_t max_velocity_urad_s{5000000}; /*!< 最大速度限幅 (urad/s) */
    uint8_t max_comm_errors{5U}; /*!< 连续通信失败进入 Fault 的阈值 */
    float pos_scale_urad_per_count{1.0f}; /*!< 位置寄存器标度系数 (urad / count，必须 > 0) */
    float vel_scale_urad_s_per_count{1.0f}; /*!< 速度寄存器标度系数 (urad/s / count，必须 > 0) */
    float curr_scale_ma_per_count{1.0f}; /*!< 电流寄存器标度系数 (mA / count，必须 > 0) */
    uint32_t fault_status_mask{0xFFFFFFFFU}; /*!< kStatusFlags 中触发 DriverFault 的故障位掩码 */
    bool poll_status_flags{true}; /*!< 是否在 poll() 中轮询 kStatusFlags 状态寄存器 */
    const Tmc6460RegWrite *init_regs{nullptr}; /*!< 可选芯片初始化寄存器序列 (驻留 .rodata) */
    std::size_t init_reg_count{0U}; /*!< init_regs 条目数 */
};

class Tmc6460MotorDriver final : public IMotorDriver {
   public:
    explicit Tmc6460MotorDriver(const Tmc6460HwOps_t &hw_ops, void *hw_ctx = nullptr,
                                const Tmc6460Config &cfg = Tmc6460Config{}) noexcept
        : hw_(hw_ops), ctx_(hw_ctx), cfg_(cfg) {}

    ~Tmc6460MotorDriver() noexcept override = default;

    Tmc6460MotorDriver(const Tmc6460MotorDriver &) = delete;
    Tmc6460MotorDriver &operator=(const Tmc6460MotorDriver &) = delete;
    Tmc6460MotorDriver(Tmc6460MotorDriver &&) = delete;
    Tmc6460MotorDriver &operator=(Tmc6460MotorDriver &&) = delete;

    /* 1. IMotorDriver 接口 */
    /*! \brief 校验标度与硬件表、读校验 ChipID、写入可选 init_regs 并切入停机态 */
    InitResult init() noexcept override;
    /*! \brief 周期轮询实际位置/速度/电流寄存器（按标度换算）与 kStatusFlags 故障标志 */
    void poll(uint32_t now_ms) noexcept override;
    /*! \brief 下发位置/速度/电流闭环指令（按标度换算并执行电流/速度限幅） */
    SendResult submit(const Command &cmd) noexcept override;
    /*! \brief 拉高硬件使能脚并进入 Enabled 状态（Fault 态拒绝使能） */
    SendResult enable() noexcept override;
    /*! \brief 切入停机模式并拉低硬件使能脚（滑行卸力） */
    SendResult disable() noexcept override;
    /*! \brief 清零目标速度、切入停机模式并拉低使能脚，进入 Stop 锁存态 */
    SendResult stop() noexcept override;
    /*! \brief 清除通信错误计数、状态标志与 Fault 锁存，恢复至 Standby 态 */
    SendResult clearFault() noexcept override;
    /*! \brief 读取最近一次 poll() 刷新的电机物理状态快照 */
    bool readState(MotorState &out) const noexcept override;
    /*! \brief 获取当前驱动生命周期状态机状态 */
    ControlState controlState() const noexcept override { return state_; }
    /*! \brief 查询驱动是否已初始化且未处于 Fault 状态 */
    bool isOnline() const noexcept override {
        return initialized_ && state_ != ControlState::Fault;
    }

    /* 2. 底层寄存器访问原语（6 字节 SPI 帧） */
    /*! \brief 读取 15-bit 地址的 32-bit TMC6460 寄存器值 */
    bool readRegister(uint16_t addr, uint32_t &out_val) noexcept;
    /*! \brief 写入 15-bit 地址的 32-bit TMC6460 寄存器值 */
    bool writeRegister(uint16_t addr, uint32_t value) noexcept;

    /*! \brief 获取初始化阶段读回的芯片 ID */
    uint32_t chipId() const noexcept { return chip_id_; }
    /*! \brief 获取最近一次轮询读回的 kStatusFlags 状态寄存器原始值 */
    uint32_t statusFlags() const noexcept { return status_flags_; }
    /*! \brief 获取当前连续 SPI 通信失败计数 */
    uint8_t commErrorCount() const noexcept { return comm_err_cnt_; }

   private:
    void recordCommResult(bool ok) noexcept;

    const Tmc6460HwOps_t &hw_;
    void *ctx_{nullptr};
    Tmc6460Config cfg_{};

    ControlState state_{ControlState::Standby};
    MotorState motor_state_{};
    uint32_t chip_id_{0U};
    uint32_t status_flags_{0U};
    uint8_t comm_err_cnt_{0U};
    bool initialized_{false};
};

}  // namespace sdk::motor
