/*!
    \file       motor_types.hpp
    \brief      电机域通用值类型与返回码（设备无关、物理单位、纯值语义）
    \details    1. 统一物理单位：urad / urad/s / mA，与 sdk::finger_protocol 零换算；
                2. 零厂商协议、零寄存器号、零传输层概念；
                3. Command 与 MotorState 严格满足 is_trivially_copyable，可安全跨任务/临界区传递。
*/
#pragma once

#include <cstdint>
#include <type_traits>

namespace sdk::motor {

/*! \brief 驱动初始化结果 */
enum class InitResult : uint8_t {
    Success = 0U,
    HardwareFault,
    BusInitFailed,
    ParamInvalid,
};

/*! \brief 指令提交结果 */
enum class SendResult : uint8_t {
    Queued = 0U, /*!< 成功入队 */
    Overwritten, /*!< 旧目标被高频新值覆写 */
    Dropped,     /*!< 已过 deadline 或队列满被丢弃 */
    Busy,        /*!< 驱动正忙（协商/时序门） */
    Blocked,     /*!< 阻断态（急停/故障） */
    Expired,     /*!< 提交时即已超时 */
    NotReady,    /*!< 未初始化或未使能 */
    ParamError,  /*!< 参数非法 */
};

/*! \brief 控制模式 */
enum class ControlMode : uint8_t {
    Position = 0U, /*!< 位置闭环 */
    Velocity = 1U, /*!< 速度闭环 */
    Current  = 2U, /*!< 电流/力矩闭环 */
};

/*! \brief 电机控制生命周期（6 态） */
enum class ControlState : uint8_t {
    Standby     = 0U, /*!< 未使能待机 */
    Calibrating = 1U, /*!< 使能/失能协商中 */
    Enabled     = 2U, /*!< 已使能（伺服锁定，无活跃运动目标） */
    Running     = 3U, /*!< 运行中（跟踪运动指令） */
    Stop        = 4U, /*!< 停机锁存 */
    Fault       = 5U, /*!< 故障锁存 */
};

/*! \brief 电机自身故障原因（不含外部传感器） */
enum class MotorFault : uint8_t {
    None = 0U,
    Offline,
    DriverFault,
    OverCurrent,
    WatchdogTimeout,
};

/*! \brief 下发给电机的运动指令 */
struct Command {
    ControlMode mode{ControlMode::Position};
    int32_t     position_urad{0};   /*!< 目标电机轴角 (urad) */
    int32_t     velocity_urad_s{0}; /*!< 目标电机轴速度 (urad/s) */
    int32_t     current_ma{0};      /*!< 目标电流 (mA) */
    uint32_t    deadline_ms{0U};    /*!< 指令截止时标 (ms) */
};

/*! \brief 电机实测状态（内部编码器 + 电气量） */
struct MotorState {
    int32_t  angle_urad{0};       /*!< 电机轴角 (urad) */
    int32_t  velocity_urad_s{0};  /*!< 电机轴速度 (urad/s) */
    int32_t  current_ma{0};       /*!< 相电流 (mA) */
    int16_t  temperature_cdeg{0}; /*!< 温度 (0.01 °C) */
    uint16_t voltage_mv{0U};      /*!< 母线电压 (mV) */
    uint32_t timestamp_ms{0U};    /*!< 采样时标 (ms) */
    uint8_t  error_code{0U};      /*!< 驱动原始故障码 */
    bool     online{false};       /*!< 通信在线 */
};

static_assert(std::is_trivially_copyable_v<Command>, "Command must be trivially copyable");
static_assert(std::is_trivially_copyable_v<MotorState>, "MotorState must be trivially copyable");

} // namespace sdk::motor
