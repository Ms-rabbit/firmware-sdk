/*!
    \file       ma600.cpp
    \brief      MPS MA600 磁编码器纯 C++17 多实例驱动实现
    \note       Portions of SPI command sequences and register semantics are derived from
                Monolithic Power Systems (MPS) MagAlpha-Arduino-Library (MagAlphaGen6.cpp),
                written by Mathieu Kaelin for Monolithic Power Systems (MIT License).
*/
#include "sdk/encoder/ma600.hpp"
#include "plat/base/time_wrap.hpp"

namespace sdk::encoder {

namespace {
constexpr uint16_t kCmdReadAngle        = 0x0000U;
constexpr uint16_t kCmdReadRegPrefix    = 0xD200U;
constexpr uint16_t kCmdWriteRegUnlock   = 0xEA54U;
constexpr uint16_t kCmdStoreUnlock      = 0xEA55U;
constexpr uint16_t kCmdStoreBlock0      = 0xEA00U;
constexpr uint32_t kDelayIdleRegUs      = 1U;
} // namespace

/* =========================================================================
 * 1. 内部 SPI 帧级原语（由持有 BusGuard 的公有方法调用，复用成员 hw_ / ctx_）
 * ========================================================================= */

bool Ma600::readAngleRaw16Locked(uint16_t& out_raw) noexcept
{
    out_raw = 0U;
    return Ma600Hw_IsValid(&hw_) && hw_.transfer_u16(ctx_, kCmdReadAngle, &out_raw);
}

bool Ma600::readRegisterLocked(uint8_t reg, uint8_t& out_val) noexcept
{
    out_val = 0U;
    if (!Ma600Hw_IsValid(&hw_))
    {
        return false;
    }

    const uint16_t cmd_frame = static_cast<uint16_t>(kCmdReadRegPrefix | static_cast<uint16_t>(reg));
    if (!hw_.transfer_u16(ctx_, cmd_frame, nullptr))
    {
        return false;
    }
    hw_.delay_us(ctx_, kDelayIdleRegUs);

    uint16_t rx_word = 0U;
    if (!hw_.transfer_u16(ctx_, kCmdReadAngle, &rx_word))
    {
        return false;
    }
    hw_.delay_us(ctx_, kDelayIdleRegUs);

    out_val = static_cast<uint8_t>(rx_word & 0x00FFU);
    return true;
}

bool Ma600::writeRegisterLocked(uint8_t reg, uint8_t value, uint8_t* out_echo) noexcept
{
    if (out_echo != nullptr)
    {
        *out_echo = 0U;
    }
    if (!Ma600Hw_IsValid(&hw_))
    {
        return false;
    }

    if (!hw_.transfer_u16(ctx_, kCmdWriteRegUnlock, nullptr))
    {
        return false;
    }
    hw_.delay_us(ctx_, kDelayIdleRegUs);

    const uint16_t payload =
        static_cast<uint16_t>((static_cast<uint16_t>(reg) << 8U) | static_cast<uint16_t>(value));
    if (!hw_.transfer_u16(ctx_, payload, nullptr))
    {
        return false;
    }
    hw_.delay_us(ctx_, kDelayIdleRegUs);

    uint16_t rx_word = 0U;
    if (!hw_.transfer_u16(ctx_, kCmdReadAngle, &rx_word))
    {
        return false;
    }
    hw_.delay_us(ctx_, kDelayIdleRegUs);

    if (out_echo != nullptr)
    {
        *out_echo = static_cast<uint8_t>(rx_word & 0x00FFU);
    }
    return true;
}

/* =========================================================================
 * 2. 数据清洗与错误计数
 * ========================================================================= */

void Ma600::incrementErrorCount() noexcept
{
    if (error_count_ < 255U)
    {
        ++error_count_;
    }
    if (error_count_ > kMaxErrorTolerance)
    {
        fault_ = true;
    }
}

Ma600AngleSample Ma600::sanitizeAndUpdate(uint16_t raw_data) noexcept
{
    /* 断线/短路识别：全 0 或全 1 */
    if ((raw_data == 0x0000U) || (raw_data == 0xFFFFU))
    {
        incrementErrorCount();
        return Ma600AngleSample{angle_lsb_, false};
    }

    /* 首帧合法数据直接建立基准 */
    if (!is_initialized_angle_)
    {
        angle_lsb_            = raw_data;
        fault_                = false;
        is_initialized_angle_ = true;
        error_count_          = 0U;
        return Ma600AngleSample{raw_data, true};
    }

    /* 360° 过零环形最短距离毛刺过滤 */
    int32_t delta = static_cast<int32_t>(raw_data) - static_cast<int32_t>(angle_lsb_);
    if (delta < 0)
    {
        delta = -delta;
    }
    if (delta > 32768)
    {
        delta = 65536 - delta;
    }
    if (delta > kMaxPhysicalDeltaLsb)
    {
        incrementErrorCount();
        return Ma600AngleSample{angle_lsb_, false};
    }

    angle_lsb_   = raw_data;
    fault_       = false;
    error_count_ = 0U;
    return Ma600AngleSample{raw_data, true};
}

/* =========================================================================
 * 3. 生命周期与 IEncoder 实现
 * ========================================================================= */

bool Ma600::init() noexcept
{
    angle_lsb_            = 0U;
    offset_angle_lsb_     = 0U;
    dma_tx_word_          = 0U;
    dma_rx_word_          = 0U;
    last_raw_word_        = 0U;
    boot_ms_              = 0U;
    last_sample_ms_       = 0U;
    bus_lock_depth_       = 0U;
    error_count_          = 0U;
    fault_                = false;
    is_initialized_angle_ = false;
    is_async_busy_        = false;
    boot_ms_set_          = false;
    self_test_done_       = false;
    self_test_pass_       = false;
    last_transfer_ok_     = false;

    if (!Ma600Hw_IsValid(&hw_))
    {
        fault_ = true;
        return false;
    }

    const bool hw_ok = (hw_.init != nullptr) ? hw_.init(ctx_) : true;
    hw_.set_cs(ctx_, true);
    if (!hw_ok)
    {
        fault_ = true;
    }
    return hw_ok;
}

void Ma600::poll(uint32_t now_ms) noexcept
{
    if (!self_test_done_)
    {
        if (!boot_ms_set_)
        {
            boot_ms_     = now_ms;
            boot_ms_set_ = true;
        }
        if (plat::base::elapsedSince(now_ms, boot_ms_) >= self_test_delay_ms_)
        {
            self_test_pass_ = executeSelfTest();
            self_test_done_ = true;
        }
        return;
    }

    if ((!self_test_pass_) || is_async_busy_)
    {
        return;
    }

    last_sample_ms_ = now_ms;
    if (hw_.start_dma_transfer != nullptr)
    {
        (void)triggerSampleAsync();
    }
    else
    {
        (void)readAngle();
    }
}

bool Ma600::read(EncoderReading& out) const noexcept
{
    out.position_urad   = getAngleUrad();
    out.velocity_urad_s = 0;
    out.timestamp_ms    = last_sample_ms_;
    out.valid           = (!fault_) && is_initialized_angle_;
    return out.valid;
}

/* =========================================================================
 * 4. 自检、采样与通用寄存器访问
 * ========================================================================= */

bool Ma600::executeSelfTest() noexcept
{
    if (!Ma600Hw_IsValid(&hw_))
    {
        fault_ = true;
        return false;
    }

    BusGuard guard(*this);
    if (!guard.isAcquired())
    {
        return false;
    }

    /* 1. 备份寄存器 28 原值，保护其他功能位 */
    uint8_t saved_reg28 = 0U;
    if (!readRegisterLocked(ma600_reg::kCtrlDiag, saved_reg28))
    {
        fault_ = true;
        return false;
    }

    /* 2. 注入内部虚拟 90° 参考信号 */
    const uint8_t ftm_cfg = static_cast<uint8_t>(
        (saved_reg28 & static_cast<uint8_t>(~ma600_reg::kCtrl28FtmMask)) | ma600_reg::kCtrl28Ftm90Deg);
    uint8_t write_echo = 0U;
    if (!writeRegisterLocked(ma600_reg::kCtrlDiag, ftm_cfg, &write_echo) || (write_echo != ftm_cfg))
    {
        fault_ = true;
        return false;
    }
    hw_.delay_us(ctx_, 50U);

    /* 3. 单帧读取虚拟角度（绝不经 sanitizeAndUpdate，零运行时副作用） */
    uint16_t   raw_test_angle = 0U;
    const bool transfer_ok    = readAngleRaw16Locked(raw_test_angle);
    bool       is_ok          = transfer_ok &&
                                (raw_test_angle >= kFtmExpectedMinLsb) &&
                                (raw_test_angle <= kFtmExpectedMaxLsb);

    /* 4. 无论结果如何都复原寄存器 28 并校验回显与回读 */
    uint8_t    restore_echo  = 0U;
    const bool restore_wr_ok =
        writeRegisterLocked(ma600_reg::kCtrlDiag, saved_reg28, &restore_echo) &&
        (restore_echo == saved_reg28);
    hw_.delay_us(ctx_, 50U);

    uint8_t    readback_cfg  = 0xFFU;
    const bool restore_rd_ok =
        readRegisterLocked(ma600_reg::kCtrlDiag, readback_cfg) &&
        ((readback_cfg & ma600_reg::kCtrl28FtmMask) == (saved_reg28 & ma600_reg::kCtrl28FtmMask));

    is_ok = is_ok && restore_wr_ok && restore_rd_ok;
    if (!is_ok)
    {
        fault_ = true;
    }
    return is_ok;
}

bool Ma600::retrySelfTest() noexcept
{
    const bool ok   = executeSelfTest();
    self_test_done_ = true;
    self_test_pass_ = ok;
    if (ok)
    {
        fault_       = false;
        error_count_ = 0U;
    }
    return ok;
}

void Ma600::invalidateSelfTest() noexcept
{
    self_test_done_ = true;
    self_test_pass_ = false;
    fault_          = true;
}

uint16_t Ma600::getAngleRaw() const noexcept
{
    return static_cast<uint16_t>((angle_lsb_ - offset_angle_lsb_) & 0xFFFFU);
}

int32_t Ma600::getAngleUrad() const noexcept
{
    const uint16_t lsb = getAngleRaw();
    return static_cast<int32_t>((static_cast<int64_t>(lsb) * kPi2Urad) >> 16);
}

float Ma600::getAngleDeg() const noexcept
{
    const uint16_t lsb = getAngleRaw();
    return (static_cast<float>(lsb) * 360.0f) / 65536.0f;
}

Ma600AngleSample Ma600::readAngle() noexcept
{
    BusGuard guard(*this);
    if (!guard.isAcquired())
    {
        last_transfer_ok_ = false;
        return Ma600AngleSample{angle_lsb_, false};
    }

    uint16_t raw_word = 0U;
    if (!readAngleRaw16Locked(raw_word))
    {
        last_transfer_ok_ = false;
        incrementErrorCount();
        return Ma600AngleSample{angle_lsb_, false};
    }
    last_transfer_ok_ = true;
    last_raw_word_    = raw_word;
    return sanitizeAndUpdate(raw_word);
}

bool Ma600::readReg(uint8_t reg, uint8_t& out_val) noexcept
{
    out_val = 0U;
    BusGuard guard(*this);
    if (!guard.isAcquired())
    {
        return false;
    }
    return readRegisterLocked(reg, out_val);
}

bool Ma600::writeReg(uint8_t reg, uint8_t value) noexcept
{
    BusGuard guard(*this);
    if (!guard.isAcquired())
    {
        return false;
    }
    uint8_t echo = 0U;
    return writeRegisterLocked(reg, value, &echo) && (echo == value);
}

bool Ma600::startStoreBlock0() noexcept
{
    if (!Ma600Hw_IsValid(&hw_))
    {
        return false;
    }
    BusGuard guard(*this);
    if (!guard.isAcquired())
    {
        return false;
    }
    if (!hw_.transfer_u16(ctx_, kCmdStoreUnlock, nullptr))
    {
        return false;
    }
    hw_.delay_us(ctx_, kDelayIdleRegUs);
    if (!hw_.transfer_u16(ctx_, kCmdStoreBlock0, nullptr))
    {
        return false;
    }
    hw_.delay_us(ctx_, kDelayIdleRegUs);
    return true;
}

bool Ma600::finishStoreBlock0(uint8_t& out_error_flags) noexcept
{
    out_error_flags = 0xFFU;
    if (!Ma600Hw_IsValid(&hw_))
    {
        return false;
    }
    BusGuard guard(*this);
    if (!guard.isAcquired())
    {
        return false;
    }
    if (!hw_.transfer_u16(ctx_, kCmdReadAngle, nullptr))
    {
        return false;
    }
    hw_.delay_us(ctx_, kDelayIdleRegUs);
    if (!readRegisterLocked(ma600_reg::kErrorFlags, out_error_flags))
    {
        return false;
    }
    return (out_error_flags & ma600_reg::kErrorFlagsMask) == 0U;
}

bool Ma600::triggerSampleAsync() noexcept
{
    if ((bus_lock_depth_ > 0U) || is_async_busy_ || (hw_.start_dma_transfer == nullptr))
    {
        return false;
    }

    dma_tx_word_   = kCmdReadAngle;
    is_async_busy_ = true;

    if (!hw_.start_dma_transfer(ctx_, &dma_tx_word_, &dma_rx_word_, 1U))
    {
        is_async_busy_ = false;
        return false;
    }
    return true;
}

void Ma600::onDmaCompleteISR() noexcept
{
    if (hw_.set_cs != nullptr)
    {
        hw_.set_cs(ctx_, true);
    }

    last_transfer_ok_ = true;
    last_raw_word_    = dma_rx_word_;
    (void)sanitizeAndUpdate(dma_rx_word_);
    is_async_busy_ = false;
}

} // namespace sdk::encoder
