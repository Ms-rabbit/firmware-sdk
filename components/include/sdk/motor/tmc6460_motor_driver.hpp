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

/*! \brief TMC6460 真实寄存器地址（10-bit 地址空间，对齐 ADI TMC6460 数据手册） */
namespace tmc6460_reg {
inline constexpr uint16_t kChipId = 0x0000U;
inline constexpr uint16_t kStatusFlags = 0x0009U;
inline constexpr uint16_t kEvents = 0x000AU; /*!< CHIP.EVENTS (W1C 锁存事件标志) */
inline constexpr uint16_t kAdcTempRaw =
    0x0084U; /*!< ADC.TEMP_RAW ([31:16]=TEMP_INT, [15:0]=TEMP_EXT) */
inline constexpr uint16_t kMccAdcEvents = 0x00C4U; /*!< MCC_ADC.EVENTS */
inline constexpr uint16_t kMccAdcTempLimits = 0x00C7U; /*!< MCC_ADC.TEMP_LIMITS */
inline constexpr uint16_t kMccMotorMotion = 0x0100U;
inline constexpr uint16_t kMccGdrv = 0x0101U;
inline constexpr uint16_t kMccPwm = 0x0102U;
inline constexpr uint16_t kMccStatus = 0x0105U; /*!< MCC_CONFIG.MCC_STATUS (CH1..3 过温状态/事件) */
inline constexpr uint16_t kFocTargetCurr = 0x014EU;
inline constexpr uint16_t kFocTargetVel = 0x0150U;
inline constexpr uint16_t kFocTargetPos = 0x0152U;
inline constexpr uint16_t kFocActualCurr = 0x0153U;
inline constexpr uint16_t kFocActualVel = 0x0154U;
inline constexpr uint16_t kFocActualPos = 0x0155U;
inline constexpr uint16_t kMccMotionMode = kMccMotorMotion; /*!< 兼容旧别名 */
}  // namespace tmc6460_reg

/*! \brief TMC6460 CHIP.STATUS_FLAGS (0x0009) / CHIP.EVENTS (0x000A) 关键位掩码 */
namespace tmc6460_flag {
inline constexpr uint32_t kResetEvent =
    0x00000001U; /*!< Bit 0: RST_EVENT (CHIP.EVENTS 专用：芯片复位) */
inline constexpr uint32_t kSpiFail = 0x00000002U; /*!< Bit 1: SPI_FAIL (超时/帧长错误) */
inline constexpr uint32_t kVcciofFail = 0x00000008U; /*!< Bit 3: VCCIOF_FAIL (<1.85V) */
inline constexpr uint32_t kShortUvMask = 0x00001070U; /*!< Bits 4,5,6,12: CP/UV/PWR/SHRT 硬件故障 */
inline constexpr uint32_t kClkPllFail = 0x00000080U; /*!< Bit 7: CLK_PLL_FAIL */
inline constexpr uint32_t kExtResFail = 0x00000100U; /*!< Bit 8: EXT_RES_FAIL */
inline constexpr uint32_t kAdcFail = 0x00000200U; /*!< Bit 9: ADC_FAIL */
inline constexpr uint32_t kTempLimitFail =
    0x00000400U; /*!< Bit 10: TEMP_LIMIT_FAIL_STATUS (片内结温 > 165°C) */
inline constexpr uint32_t kVelFail = 0x00000800U; /*!< Bit 11: VEL_FAIL (>599Hz 驱动级自动关断) */
inline constexpr uint32_t kOtFail =
    0x00002000U; /*!< Bit 13: OT_FAIL_STATUS (驱动级过温关断 > 165°C) */
inline constexpr uint32_t kOvertempMask = kTempLimitFail | kOtFail;
inline constexpr uint32_t kOvVmFail = 0x10000000U; /*!< Bit 28: OV_VM_LIMIT_FAIL (母线过压) */
inline constexpr uint32_t kOvertempWarn = 0x20000000U; /*!< Bit 29: OVERTEMP_WARN_STATUS */
inline constexpr uint32_t kSysReadyState = 0x40000000U; /*!< Bit 30: SYS_READY_STATE (功率级失能) */
inline constexpr uint32_t kGdrvOnState = 0x80000000U; /*!< Bit 31: GDRV_ON_STATE (功率级使能) */

/*!< 非过温类致命状态/事件掩码（避免与 kOvertempMask 重叠） */
inline constexpr uint32_t kNonOtFatalStatusMask =
    kVcciofFail | kShortUvMask | kClkPllFail | kAdcFail | kVelFail;
inline constexpr uint32_t kNonOtFatalEventMask = kResetEvent | kNonOtFatalStatusMask;
/*!< 纳入 kAnyChipEvent 上报的全部真实芯片事件位 (0x30003FFB，过滤 Bit15/Bit25/Bit30/Bit31) */
inline constexpr uint32_t kRealChipEventMask =
    kNonOtFatalEventMask | kSpiFail | kExtResFail | kOvertempMask | kOvVmFail | kOvertempWarn;
}  // namespace tmc6460_flag

/*! \brief TMC6460 精简诊断状态位（用于 CAN/USB 遥测与故障 sub_reason 映射） */
namespace tmc6460_diag {
inline constexpr uint8_t kGdrvOn = 0x01U; /*!< Bit0: 硬件功率级使能中 (GDRV_ON_STATE=1) */
inline constexpr uint8_t kChipTempWarn = 0x02U; /*!< Bit1: 芯片结温软预警 (>= warn 阈值) */
inline constexpr uint8_t kChipTempSoftCutoff = 0x04U; /*!< Bit2: 芯片结温软切断 (>= cutoff 阈值) */
inline constexpr uint8_t kChipHwOvertemp =
    0x08U; /*!< Bit3: 芯片 165°C 硬件热关断 (OT_FAIL/TEMP_LIMIT_FAIL) */
inline constexpr uint8_t kUnexpectedDisable =
    0x10U; /*!< Bit4: 软件使能中但 GDRV_ON_STATE 异常归零 */
inline constexpr uint8_t kShortOrUvFault = 0x20U; /*!< Bit5: 短路/欠压/电荷泵/复位/过频等硬件故障 */
inline constexpr uint8_t kDriverStateFault =
    0x40U; /*!< Bit6: 驱动状态机处于 ControlState::Fault (含 SPI 离线) */
inline constexpr uint8_t kAnyChipEvent =
    0x80U; /*!< Bit7: CHIP.EVENTS (0x000A) 存在真实硬件事件位 */
}  // namespace tmc6460_diag

/*! \brief TMC6460 启动阶段可选寄存器写入项（支持整寄存器直写、读-改-写掩码与可选延时） */
struct Tmc6460RegWrite {
    uint16_t addr{0U}; /*!< 10-bit 寄存器地址 */
    uint32_t value{0U}; /*!< 写入值（mask 非全 1 时须已对齐到目标位域） */
    uint32_t mask{0xFFFFFFFFU}; /*!< 位掩码：0xFFFFFFFF 整寄存器直写，其余执行读-改-写 */
    uint16_t delay_ms{0U}; /*!< 写入后可选延时 (ms)，通过 hw_.delay_ms 执行 */
};

struct Tmc6460Config {
    uint32_t expected_chip_id{0U}; /*!< 非 0 时在 init() 校验芯片 ID */
    int32_t min_current_ma{-1200}; /*!< 最小相电流下限 (mA RMS，支持非对称限幅) */
    int32_t max_current_ma{1200}; /*!< 最大相电流上限 (mA RMS，须 >= min_current_ma) */
    int32_t min_velocity_urad_s{-5000000}; /*!< 最小速度下限 (urad/s，支持非对称限幅) */
    int32_t max_velocity_urad_s{5000000}; /*!< 最大速度上限 (urad/s，须 >= min_velocity_urad_s) */
    bool enable_position_limits{false}; /*!< 是否在位置模式启用非对称软件限位 */
    int32_t min_position_urad{0}; /*!< 位置模式下限 (urad，enable_position_limits=true 时生效) */
    int32_t max_position_urad{0}; /*!< 位置模式上限 (urad，须 >= min_position_urad) */
    uint8_t max_comm_errors{5U}; /*!< 连续通信失败进入 Fault 的阈值 */
    float pos_scale_urad_per_count{1.0f}; /*!< 位置寄存器标度系数 (urad / count，必须 > 0) */
    float vel_scale_urad_s_per_count{1.0f}; /*!< 速度寄存器标度系数 (urad/s / count，必须 > 0) */
    float curr_scale_ma_per_count{1.0f}; /*!< 电流寄存器标度系数 (mA / count，必须 > 0) */
    uint32_t fault_status_mask{
        0x00003470U}; /*!< kStatusFlags 致命硬件故障位掩码（CP/UV/PWR/SHRT/TEMP_LIMIT/OT） */
    bool poll_status_flags{true}; /*!< 是否在每次 poll() 中轮询 kStatusFlags 状态寄存器 */
    bool poll_thermal_diag{false}; /*!< 是否低频轮询芯片结温(0x0084)、事件(0x000A)与驱动状态诊断 */
    uint32_t diag_poll_period_ms{100U}; /*!< 芯片温度与诊断轮询周期 (ms，默认 100ms = 10Hz) */
    float chip_temp_warn_degc{130.0f}; /*!< 芯片结温软预警阈值 (°C) */
    float chip_temp_cutoff_degc{150.0f}; /*!< 芯片结温软切断阈值 (°C，早于 165°C 硬件热关断) */
    float chip_temp_recover_degc{120.0f}; /*!< 芯片结温预警滞回恢复阈值 (°C) */
    bool detect_unexpected_disable{false}; /*!< 使能中若 GDRV_ON_STATE==0 则立即判为异常退使能 */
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

    /* 2. 底层寄存器访问原语（6 字节 SPI 帧，读为 2 次流水线传输） */
    /*! \brief 读取 10-bit 地址的 32-bit TMC6460 寄存器值（2×6B 流水线读） */
    bool readRegister(uint16_t addr, uint32_t &out_val) noexcept;
    /*! \brief 写入 10-bit 地址的 32-bit TMC6460 寄存器值 */
    bool writeRegister(uint16_t addr, uint32_t value) noexcept;
    /*! \brief 对指定寄存器的位域执行读-改-写（保留其余位默认配置） */
    bool writeField(uint16_t addr, uint32_t mask, uint8_t shift, uint32_t value) noexcept;

    /*! \brief 获取初始化阶段读回的芯片 ID */
    uint32_t chipId() const noexcept { return chip_id_; }
    /*! \brief 获取最近一次轮询读回的 kStatusFlags 状态寄存器原始值 */
    uint32_t statusFlags() const noexcept { return status_flags_; }
    /*! \brief 获取最近一次轮询读回的 kEvents (0x000A) 锁存事件原始值 */
    uint32_t chipEvents() const noexcept { return chip_events_; }
    /*! \brief 获取最近一次轮询读回的 kMccStatus (0x0105) 原始值 */
    uint32_t mccStatus() const noexcept { return mcc_status_; }
    /*! \brief 获取单相过温状态/事件掩码 (Bit0..2=CH1..3 STATUS, Bit4..6=CH1..3 EVENT) */
    uint8_t overtempChMask() const noexcept {
        const uint8_t st = static_cast<uint8_t>((mcc_status_ >> 6U) & 0x07U);
        const uint8_t ev = static_cast<uint8_t>((mcc_status_ >> 22U) & 0x07U);
        return static_cast<uint8_t>(st | (ev << 4U));
    }
    /*! \brief 获取最近一次轮询换算后的芯片内部结温 (°C) */
    float dieTempDegC() const noexcept { return die_temp_degc_; }
    /*! \brief 芯片结温是否已成功采样至少一次 */
    bool dieTempValid() const noexcept { return die_temp_valid_; }
    /*! \brief 获取精简诊断状态位掩码 (见 tmc6460_diag) */
    uint8_t diagStatusFlags() const noexcept { return diag_flags_; }
    /*! \brief 是否处于芯片结温预警状态 */
    bool isChipTempWarn() const noexcept {
        return (diag_flags_ & tmc6460_diag::kChipTempWarn) != 0U;
    }
    /*! \brief 是否已触发芯片过温切断（软切断或 165°C 硬件热关断） */
    bool isChipOvertempCutoff() const noexcept {
        return (diag_flags_ &
                (tmc6460_diag::kChipTempSoftCutoff | tmc6460_diag::kChipHwOvertemp)) != 0U;
    }
    /*! \brief 是否已触发芯片异常失能/短路/欠压 */
    bool isChipDriverFault() const noexcept {
        return (diag_flags_ & (tmc6460_diag::kUnexpectedDisable | tmc6460_diag::kShortOrUvFault)) !=
               0U;
    }
    /*! \brief 获取最近一次轮询读回的原始位置寄存器值 (FOC_PID_POSITION_ACTUAL) */
    int32_t rawPosition() const noexcept { return raw_pos_; }
    /*! \brief 获取最近一次轮询读回的原始速度寄存器值 (FOC_PID_VELOCITY_ACTUAL) */
    int32_t rawVelocity() const noexcept { return raw_vel_; }
    /*! \brief 获取最近一次轮询读回的原始力矩/励磁寄存器值 (FOC_PID_TORQUE_FLUX_ACTUAL) */
    uint32_t rawTorqueFlux() const noexcept { return raw_torque_flux_; }
    /*! \brief 获取当前连续 SPI 通信失败计数 */
    uint8_t commErrorCount() const noexcept { return comm_err_cnt_; }

   private:
    void recordCommResult(bool ok) noexcept;
    void pollThermalDiag(uint32_t now_ms) noexcept;
    void latchDriverFault(uint8_t diag_bit) noexcept;

    const Tmc6460HwOps_t &hw_;
    void *ctx_{nullptr};
    Tmc6460Config cfg_{};

    ControlState state_{ControlState::Standby};
    MotorState motor_state_{};
    uint32_t chip_id_{0U};
    uint32_t status_flags_{0U};
    uint32_t chip_events_{0U};
    uint32_t mcc_status_{0U};
    float die_temp_degc_{25.0f};
    uint32_t last_diag_poll_ms_{0U};
    int32_t raw_pos_{0};
    int32_t raw_vel_{0};
    uint32_t raw_torque_flux_{0U};
    uint8_t active_motion_mode_{0xFFU};
    uint8_t diag_flags_{0U};
    uint8_t diag_poll_step_{0U};
    uint8_t enable_grace_polls_{0U};
    uint8_t comm_err_cnt_{0U};
    bool die_temp_valid_{false};
    bool diag_polled_once_{false};
    bool initialized_{false};
};

}  // namespace sdk::motor