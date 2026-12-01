/*!
    \file       joint_controller.hpp
    \brief      关节外环控制器（纯领域、零 I/O、静态确定性内存）
    \details    1. 内部整定单位为 deg / 关节侧 rpm / mA（与常见 PID 调参习惯一致）；
                2. 支持两种控制模式：
                   - PositionTrim：前馈轨迹整形 + 外环 PID 微调，输出目标关节角 (deg)；
                   - VelocityCascade：串级 PID，输出目标关节转速 (关节侧 rpm)；
                3. 支持开环退化策略：未标定或反馈无效时自动清空积分与微分，不做闭环修正；
                   PositionTrim 下直通软限位与斜率整形后的参考位置，支持安全开环位置控制；
                   VelocityCascade 下安全输出 0 速。
                4. 支持无扰使能切换与目标丢失原地锁存（has_target 由 true -> false 时锁存当前整形参考）。
*/
#pragma once

#include <cstdint>

namespace sdk::motion {

/*! \brief 外环控制策略 */
enum class JointControllerMode : uint8_t {
    PositionTrim    = 0U, /*!< 前馈 + 外环微调，输出目标关节角 (deg) */
    VelocityCascade = 1U, /*!< 串级 PID，输出目标关节转速 (关节侧 rpm) */
};

/*! \brief 控制器可调参数与安全阈值 */
struct JointControllerConfig {
    JointControllerMode mode{JointControllerMode::PositionTrim};
    float               kp{0.25f};
    float               ki{1.0f};
    float               kd{0.005f};
    float               d_filter_alpha{0.20f};
    float               soft_min_deg{-100.0f};
    float               soft_max_deg{100.0f};
    float               max_slew_deg_per_s{360.0f}; /*!< 轨迹参考最大变化斜率 (deg/s)，0 = 不限速 */
    float               deadband_deg{0.05f};
    float               max_trim_deg{12.0f};        /*!< PositionTrim 模式下 PID 修正幅值上限 (deg) */
    float               max_velocity_rpm{30.0f};    /*!< VelocityCascade 模式下输出上限 (关节侧 rpm) */
    float               current_limit_ma{180.0f};   /*!< 过流积分冻结阈值 (mA)，0 = 关闭 */
    uint32_t            max_dt_ms{20U};             /*!< 单拍最大时间步长限幅 (ms)，防调度抖动积分爆发 */
};

/*! \brief 单周期控制器输入 */
struct JointControllerInput {
    float    target_deg{0.0f};
    float    feedback_deg{0.0f};
    float    current_ma{0.0f};
    uint32_t now_ms{0U};
    uint32_t generation{0U};        /*!< 活跃代次；变化时触发无扰重置并锁存当前反馈位 */
    bool     enabled{false};
    bool     has_target{false};
    bool     feedback_valid{false};
    bool     is_calibrated{false};
};

/*! \brief 单周期控制器输出（含完整可观测诊断项） */
struct JointControllerOutput {
    JointControllerMode mode{JointControllerMode::PositionTrim};
    float               target_pos_deg{0.0f};
    float               target_vel_rpm{0.0f};
    float               shaped_ref_deg{0.0f};
    float               error_deg{0.0f};
    float               p_term{0.0f};
    float               i_term{0.0f};
    float               d_term{0.0f};
    bool                should_emit{false};
    bool                open_loop{false};         /*!< true 表示本拍为开环直通策略（未标定或反馈离线） */
    bool                soft_limit_active{false}; /*!< 目标触发软限位裁剪 */
    bool                current_limited{false};   /*!< 触发过流积分冻结 */
};

/*! \brief 1kHz 关节外环控制器（零堆、零异常、零全局状态） */
class JointController final {
public:
    constexpr JointController() noexcept = default;
    ~JointController() noexcept          = default;

    JointController(const JointController&)            = delete;
    JointController& operator=(const JointController&) = delete;

    bool init(const JointControllerConfig& cfg) noexcept;
    bool updateConfig(const JointControllerConfig& cfg) noexcept;
    void reset() noexcept;
    void step(const JointControllerInput& in, JointControllerOutput& out) noexcept;

    const JointControllerConfig& config() const noexcept { return cfg_; }
    bool                         isInitialized() const noexcept { return initialized_; }
    bool                         isActive() const noexcept { return active_; }
    float                        integral() const noexcept { return integral_; }
    float                        shapedRefDeg() const noexcept { return ref_deg_; }
    float                        holdDeg() const noexcept { return hold_deg_; }

private:
    static bool  validateConfig(const JointControllerConfig& cfg) noexcept;
    static float clampFloat(float v, float lo, float hi) noexcept;

    JointControllerConfig cfg_{};
    bool                  initialized_{false};
    bool                  active_{false};
    bool                  had_target_{false};
    uint32_t              active_generation_{0U};
    uint32_t              last_ms_{0U};

    float hold_deg_{0.0f};
    float ref_deg_{0.0f};
    float prev_fb_deg_{0.0f};
    float d_filtered_{0.0f};
    float integral_{0.0f};
};

} // namespace sdk::motion
