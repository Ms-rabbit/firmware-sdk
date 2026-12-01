/*!
    \file       joint_types.hpp
    \brief      关节（机构）域值类型、故障枚举与单位换算（纯值语义、零 I/O）
    \details    1. 描述关节机构域：融合状态、机构配置、控制指令与关节专属故障；
                2. 内嵌 sdk::motor::MotorState 复用电机状态，不重复定义电机字段；
                3. 支持双编码器轴（外部编码器 + 电机降级）与纯电机轴（use_external_encoder = false）；
                4. 统一系统物理单位为 urad / urad/s / uNm，并内建与 deg / rpm 的 constexpr 边界换算。
*/
#pragma once

#include "sdk/motor/motor_types.hpp"
#include <climits>
#include <cstdint>
#include <type_traits>

namespace sdk::motion {

/* =========================================================================
 * 1. 单位常量与 constexpr 边界换算（urad / urad/s <-> deg / rpm）
 * ========================================================================= */
inline constexpr float kRadPerDeg  = 0.017453292519943295f; /*!< pi / 180 */
inline constexpr float kDegPerRad  = 57.29577951308232f;    /*!< 180 / pi */
inline constexpr float kRpmPerRadS = 9.549296585513721f;    /*!< 60 / (2 * pi) */
inline constexpr float kRadSPerRpm = 0.10471975511965977f;  /*!< 2 * pi / 60 */

namespace detail {

constexpr int32_t roundFloatToI32(float v) noexcept
{
    return (v >= 0.0f) ? static_cast<int32_t>(v + 0.5f) : static_cast<int32_t>(v - 0.5f);
}

} // namespace detail

constexpr int32_t degToUrad(float deg) noexcept
{
    return detail::roundFloatToI32(deg * kRadPerDeg * 1e6f);
}

constexpr float uradToDeg(int32_t urad) noexcept
{
    return (static_cast<float>(urad) * 1e-6f) * kDegPerRad;
}

constexpr int32_t rpmToUrads(float rpm) noexcept
{
    return detail::roundFloatToI32(rpm * kRadSPerRpm * 1e6f);
}

constexpr float uradsToRpm(int32_t urad_s) noexcept
{
    return (static_cast<float>(urad_s) * 1e-6f) * kRpmPerRadS;
}

/* =========================================================================
 * 2. 关节控制模式（关节语义：位置 / 速度 / 力矩）
 * ========================================================================= */
enum class JointMode : uint8_t {
    Position = 0U,
    Velocity = 1U,
    Torque   = 2U,
};

/* =========================================================================
 * 3. 关节专属故障（电机自身故障见 sdk::motor::MotorFault）
 * ========================================================================= */
enum class JointFault : uint8_t {
    None = 0U,
    SensorTimeout,    /*!< 主反馈传感器离线或超时（外编码器或纯电机轴的电机反馈） */
    NotCalibrated,    /*!< 零位未标定（仅允许开环位置/速度/力矩，禁止外环闭环） */
    SoftLimitReached, /*!< 关节实测角度超出软限位区间 */
};

/* =========================================================================
 * 4. 关节指令（关节空间；由 Joint 换算成 sdk::motor::Command）
 * ========================================================================= */
struct JointCommand {
    JointMode mode{JointMode::Position};
    int32_t   position_urad{0};   /*!< 目标关节角 (urad) */
    int32_t   velocity_urad_s{0}; /*!< 目标关节角速度 (urad/s) */
    int32_t   torque_unm{0};      /*!< 目标关节力矩 (uNm)，仅 Torque 模式有效 */
    uint32_t  deadline_ms{0U};    /*!< 目标截止时标 (ms)；0 表示永不过期 */
};

/* =========================================================================
 * 5. 关节融合状态（电机内部状态 + 外部编码器融合后的关节物理量）
 * ========================================================================= */
struct JointState {
    int32_t                angle_urad{0};      /*!< 关节角 (urad)；未标定时为相对上电零点的开环角 */
    int32_t                velocity_urad_s{0}; /*!< 关节角速度 (urad/s) */
    int32_t                torque_unm{0};      /*!< 关节力矩 (uNm) = direction * Kt * current_ma * gear_ratio */
    uint32_t               timestamp_ms{0U};   /*!< 融合时标 (ms) */
    JointFault             fault{JointFault::None}; /*!< 关节专属故障状态 */
    bool                   encoder_valid{false};    /*!< 主反馈新鲜有效（双编码器看外编码器，纯电机轴看 motor.online） */
    bool                   calibrated{false};       /*!< 零位是否已标定 */
    sdk::motor::MotorState motor{};                 /*!< 内嵌电机状态（不重复定义电机字段） */
};

/* =========================================================================
 * 6. 关节机构配置（板级/轴级参数，单轴独立实例化）
 * ========================================================================= */
struct JointConfig {
    int8_t   direction{1};                     /*!< 极性 (+1 / -1) */
    bool     use_external_encoder{true};       /*!< true=双编码器融合；false=纯电机内部编码器轴 */
    float    gear_ratio{1.0f};                 /*!< 减速比 (电机转角 / 关节转角, > 0) */
    int32_t  encoder_full_scale_urad{6283185}; /*!< 外部编码器单圈满量程 (2pi rad)；0 表示多圈线性编码器不做回绕 */
    uint32_t encoder_timeout_ms{50U};          /*!< 外部编码器超时门限 (ms) */
    int32_t  soft_min_urad{-1745329};          /*!< 软限位下限 (-100 deg) */
    int32_t  soft_max_urad{1745329};           /*!< 软限位上限 (+100 deg) */
    int32_t  max_velocity_urad_s{209439};      /*!< 关节角速度上限 (urad/s, 约 2 rpm) */
    int32_t  max_torque_unm{INT32_MAX};        /*!< 关节力矩上限 (uNm)，INT32_MAX 表示不额外限幅 */
    float    torque_constant_unm_per_ma{0.0f}; /*!< 电机扭矩常数 Kt (uNm/mA)；0 表示未标定，力矩模式不可用 */
};

static_assert(std::is_trivially_copyable_v<JointCommand>, "JointCommand must be trivially copyable");
static_assert(std::is_trivially_copyable_v<JointState>, "JointState must be trivially copyable");
static_assert(std::is_trivially_copyable_v<JointConfig>, "JointConfig must be trivially copyable");

} // namespace sdk::motion
