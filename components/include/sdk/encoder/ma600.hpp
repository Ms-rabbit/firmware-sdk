/*!
    \file       ma600.hpp
    \brief      MPS MA600 磁编码器纯 C++17 多实例驱动类
    \details    1. 零库内全局实例：构造时注入一次 Ma600HwOps_t + void *ctx，支持单板多颗独立实例化；
                2. 所有 SPI 帧收发均内聚在 Ma600 内部并受 BusGuard 保护，杜绝外部绕过互斥锁访问总线；
                3. 内置零副作用 FTM 90° 自检、断线/过零毛刺滤除与非阻塞 DMA 流水线。

    \note       Portions of SPI command sequences and register semantics are derived from
                Monolithic Power Systems (MPS) MagAlpha-Arduino-Library (MagAlphaGen6.cpp),
                written by Mathieu Kaelin for Monolithic Power Systems (MIT License).
*/
#pragma once

#include "sdk/encoder/encoder.hpp"
#include "sdk/encoder/ma600_hw.h"
#include <cstdint>

namespace sdk::encoder {

/*! \brief MA600 常用寄存器地址与掩码常量（配合 Ma600::readReg / writeReg 使用） */
namespace ma600_reg {
inline constexpr uint8_t kZeroLow        = 0x00U;
inline constexpr uint8_t kZeroHigh       = 0x01U;
inline constexpr uint8_t kBct            = 0x02U;
inline constexpr uint8_t kEt             = 0x03U;
inline constexpr uint8_t kErrorFlags     = 0x1AU;
inline constexpr uint8_t kCtrlDiag       = 0x1CU;
inline constexpr uint8_t kRegmapId       = 0x1EU;
inline constexpr uint8_t kPid            = 0x1FU;

inline constexpr uint8_t kErrorFlagsMask = 0x87U;
inline constexpr uint8_t kCtrl28FtmMask  = 0x07U;
inline constexpr uint8_t kCtrl28Ftm90Deg = 0x03U;
inline constexpr uint8_t kPidMask        = 0x3FU;
inline constexpr uint8_t kExpectedPid    = 60U;
} // namespace ma600_reg

struct Ma600AngleSample {
    uint16_t raw_lsb{0U};
    bool     is_valid{false};
};

class Ma600 final : public IEncoder {
public:
    static constexpr uint16_t kFtmExpectedMinLsb      = 16000U;
    static constexpr uint16_t kFtmExpectedMaxLsb      = 16800U;
    static constexpr int32_t  kMaxPhysicalDeltaLsb    = 5000;
    static constexpr uint8_t  kMaxErrorTolerance      = 5U;
    static constexpr int64_t  kPi2Urad                = 6283185LL;
    static constexpr uint32_t kDefaultSelfTestDelayMs = 1500U;

    static_assert(kMaxErrorTolerance < 255U, "kMaxErrorTolerance must be strictly less than 255");

    explicit Ma600(const Ma600HwOps_t& hw_ops,
                   void*               hw_ctx             = nullptr,
                   uint32_t            self_test_delay_ms = kDefaultSelfTestDelayMs) noexcept
        : hw_(hw_ops),
          ctx_(hw_ctx),
          self_test_delay_ms_(self_test_delay_ms)
    {
    }

    ~Ma600() noexcept override = default;

    Ma600(const Ma600&)            = delete;
    Ma600& operator=(const Ma600&) = delete;
    Ma600(Ma600&&)                 = delete;
    Ma600& operator=(Ma600&&)      = delete;

    /* 1. IEncoder 生命周期与物理量读取 */
    bool init() noexcept override;
    void poll(uint32_t now_ms) noexcept override;
    bool read(EncoderReading& out) const noexcept override;
    bool isOnline() const noexcept override { return !fault_; }

    /* 2. 阻塞采样与非阻塞 DMA 流水线 */
    Ma600AngleSample readAngle() noexcept;
    bool             triggerSampleAsync() noexcept;
    void             onDmaCompleteISR() noexcept;
    bool             isAsyncBusy() const noexcept { return is_async_busy_; }

    /* 3. 自检、零偏与内存快照查询 */
    bool     executeSelfTest() noexcept;
    bool     retrySelfTest() noexcept;
    void     invalidateSelfTest() noexcept;
    bool     isSelfTestDone() const noexcept { return self_test_done_; }
    bool     isSelfTestPassed() const noexcept { return self_test_pass_; }
    void     setOffset(uint16_t offset_lsb) noexcept { offset_angle_lsb_ = offset_lsb; }
    uint16_t getOffset() const noexcept { return offset_angle_lsb_; }
    uint16_t getAngleRaw() const noexcept;
    int32_t  getAngleUrad() const noexcept;
    float    getAngleDeg() const noexcept;
    uint8_t  errorCount() const noexcept { return error_count_; }
    bool     isInitializedAngle() const noexcept { return is_initialized_angle_; }
    uint16_t lastRawWord() const noexcept { return last_raw_word_; }
    bool     lastTransferOk() const noexcept { return last_transfer_ok_; }

    /* 4. 通用寄存器访问与非阻塞 NVM Block 0 烧录原语（全部自动受 BusGuard 保护） */
    bool readReg(uint8_t reg, uint8_t& out_val) noexcept;
    bool writeReg(uint8_t reg, uint8_t value) noexcept;
    bool startStoreBlock0() noexcept;
    bool finishStoreBlock0(uint8_t& out_error_flags) noexcept;

private:
    class BusGuard final {
    public:
        explicit BusGuard(Ma600& parent) noexcept : parent_(parent)
        {
            if ((!parent_.is_async_busy_) && (parent_.bus_lock_depth_ < 255U))
            {
                ++parent_.bus_lock_depth_;
                acquired_ = true;
            }
        }

        ~BusGuard() noexcept
        {
            if (acquired_)
            {
                --parent_.bus_lock_depth_;
            }
        }

        bool isAcquired() const noexcept { return acquired_; }

        BusGuard(const BusGuard&)            = delete;
        BusGuard& operator=(const BusGuard&) = delete;

    private:
        Ma600& parent_;
        bool   acquired_{false};
    };

    bool             readAngleRaw16Locked(uint16_t& out_raw) noexcept;
    bool             readRegisterLocked(uint8_t reg, uint8_t& out_val) noexcept;
    bool             writeRegisterLocked(uint8_t reg, uint8_t value, uint8_t* out_echo = nullptr) noexcept;
    Ma600AngleSample sanitizeAndUpdate(uint16_t raw_data) noexcept;
    void             incrementErrorCount() noexcept;

    const Ma600HwOps_t& hw_;
    void*               ctx_{nullptr};
    uint32_t            self_test_delay_ms_{kDefaultSelfTestDelayMs};

    uint16_t angle_lsb_{0U};
    uint16_t offset_angle_lsb_{0U};
    uint16_t dma_tx_word_{0U};
    uint16_t dma_rx_word_{0U};
    uint16_t last_raw_word_{0U};
    uint32_t boot_ms_{0U};
    uint32_t last_sample_ms_{0U};
    uint8_t  bus_lock_depth_{0U};
    uint8_t  error_count_{0U};
    bool     fault_{false};
    bool     is_initialized_angle_{false};
    bool     is_async_busy_{false};
    bool     boot_ms_set_{false};
    bool     self_test_done_{false};
    bool     self_test_pass_{false};
    bool     last_transfer_ok_{false};
};

} // namespace sdk::encoder
