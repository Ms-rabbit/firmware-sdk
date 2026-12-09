#include <gtest/gtest.h>

#include "sdk/encoder/kth7823.hpp"
#include "sdk/motor/pwm_motor_driver.hpp"
#include "sdk/motor/tmc6460_motor_driver.hpp"
#include "sdk/periph/pwm_fan.hpp"
#include "sdk/periph/rgb_led.hpp"
#include "sdk/temperature/ntc_sensor.hpp"

#include <cmath>
#include <limits>
#include <unordered_map>

namespace {

/* ==================== 1. Kth7823 Fake & Tests ==================== */
struct FakeKthCtx {
    uint16_t next_raw{16384U};
    bool     transfer_ok{true};
};

bool fakeKthXfer(void* ctx, uint16_t, uint16_t* p_rx)
{
    auto* c = static_cast<FakeKthCtx*>(ctx);
    if (!c->transfer_ok) {
        return false;
    }
    if (p_rx != nullptr) {
        *p_rx = c->next_raw;
    }
    return true;
}

TEST(Kth7823Test, ReadsNormalizedAngleAndDetectsDisconnect)
{
    FakeKthCtx            ctx{};
    const Kth7823HwOps_t  ops{nullptr, fakeKthXfer};
    sdk::encoder::Kth7823Config cfg{};
    cfg.zero_offset_lsb = 16384U; /* 90 deg */
    cfg.fault_threshold = 3U;

    sdk::encoder::Kth7823 enc(ops, &ctx, cfg);
    ASSERT_TRUE(enc.init());

    ctx.next_raw = 32768U; /* 180 deg -> +90 deg relative */
    enc.poll(10U);
    sdk::encoder::EncoderReading rd{};
    ASSERT_TRUE(enc.read(rd));
    EXPECT_NEAR(enc.angleDeg(), 90.0f, 0.1f);
    EXPECT_TRUE(enc.isOnline());

    /* 连续 3 次 0xFFFF 触发断线故障 */
    ctx.next_raw = 0xFFFFU;
    enc.poll(20U);
    enc.poll(30U);
    enc.poll(40U);
    EXPECT_FALSE(enc.isOnline());
    EXPECT_NE(enc.faultMask() & static_cast<uint8_t>(sdk::encoder::Kth7823Fault::Disconnect), 0U);
}

/* ==================== 2. Tmc6460 Fake & Tests ==================== */
struct FakeTmcCtx {
    std::unordered_map<uint16_t, uint32_t> regs;
    bool                                   spi_ok{true};
    bool                                   enable_pin{false};
};

bool fakeTmcSpi(void* ctx, uint8_t* buf, size_t len)
{
    auto* c = static_cast<FakeTmcCtx*>(ctx);
    if (!c->spi_ok || len != 6U) {
        return false;
    }
    const bool     is_write = (buf[0] & 0x80U) != 0U;
    const uint16_t addr     = static_cast<uint16_t>((static_cast<uint16_t>(buf[0] & 0x7FU) << 8U) | buf[1]);
    if (is_write) {
        const uint32_t val = (static_cast<uint32_t>(buf[2]) << 24U) |
                             (static_cast<uint32_t>(buf[3]) << 16U) |
                             (static_cast<uint32_t>(buf[4]) << 8U) |
                             static_cast<uint32_t>(buf[5]);
        c->regs[addr] = val;
    } else {
        const uint32_t val = c->regs[addr];
        buf[2]             = static_cast<uint8_t>((val >> 24U) & 0xFFU);
        buf[3]             = static_cast<uint8_t>((val >> 16U) & 0xFFU);
        buf[4]             = static_cast<uint8_t>((val >> 8U) & 0xFFU);
        buf[5]             = static_cast<uint8_t>(val & 0xFFU);
    }
    return true;
}

void fakeTmcEnable(void* ctx, bool en)
{
    static_cast<FakeTmcCtx*>(ctx)->enable_pin = en;
}

TEST(Tmc6460MotorDriverTest, InitEnableClampAndReadState)
{
    FakeTmcCtx ctx{};
    ctx.regs[sdk::motor::tmc6460_reg::kChipId]       = 0x64600001U;
    ctx.regs[sdk::motor::tmc6460_reg::kFocActualPos] = 12345U;
    ctx.regs[sdk::motor::tmc6460_reg::kFocActualVel] = 500U;
    ctx.regs[sdk::motor::tmc6460_reg::kFocActualCurr] = 250U;

    const Tmc6460HwOps_t      ops{nullptr, fakeTmcSpi, fakeTmcEnable, nullptr};
    sdk::motor::Tmc6460Config cfg{};
    cfg.expected_chip_id = 0x64600001U;
    cfg.max_current_ma   = 1000;

    sdk::motor::Tmc6460MotorDriver drv(ops, &ctx, cfg);
    ASSERT_EQ(drv.init(), sdk::motor::InitResult::Success);
    EXPECT_EQ(drv.chipId(), 0x64600001U);
    EXPECT_EQ(drv.enable(), sdk::motor::SendResult::Queued);
    EXPECT_TRUE(ctx.enable_pin);

    sdk::motor::Command cmd{};
    cmd.mode       = sdk::motor::ControlMode::Current;
    cmd.current_ma = 2500; /* 超过 1000mA 应自动钳位 */
    EXPECT_EQ(drv.submit(cmd), sdk::motor::SendResult::Queued);
    EXPECT_EQ(ctx.regs[sdk::motor::tmc6460_reg::kFocTargetCurr], 1000U);

    drv.poll(100U);
    sdk::motor::MotorState st{};
    ASSERT_TRUE(drv.readState(st));
    EXPECT_EQ(st.angle_urad, 12345);
    EXPECT_EQ(st.velocity_urad_s, 500);
    EXPECT_EQ(st.current_ma, 250);
}

/* ==================== 3. PwmMotorDriver Fake & Tests ==================== */
struct FakePwmCtx {
    bool     enabled{false};
    bool     forward{true};
    uint16_t duty{0U};
};

void fakePwmEn(void* ctx, bool en) { static_cast<FakePwmCtx*>(ctx)->enabled = en; }
void fakePwmDir(void* ctx, bool fwd) { static_cast<FakePwmCtx*>(ctx)->forward = fwd; }
void fakePwmDuty(void* ctx, uint16_t d) { static_cast<FakePwmCtx*>(ctx)->duty = d; }

TEST(PwmMotorDriverTest, ClampsDutyInvertsDirAndTriggersWatchdog)
{
    FakePwmCtx                ctx{};
    const PwmMotorHwOps_t     ops{nullptr, fakePwmEn, fakePwmDir, fakePwmDuty};
    sdk::motor::PwmMotorConfig cfg{};
    cfg.max_duty_permille   = 800U;
    cfg.full_scale_cmd      = 1000;
    cfg.invert_direction    = true;
    cfg.watchdog_timeout_ms = 50U;

    sdk::motor::PwmMotorDriver drv(ops, &ctx, cfg);
    ASSERT_EQ(drv.init(), sdk::motor::InitResult::Success);
    ASSERT_EQ(drv.enable(), sdk::motor::SendResult::Queued);

    sdk::motor::Command cmd{};
    cmd.mode       = sdk::motor::ControlMode::Current;
    cmd.current_ma = 950;
    drv.poll(10U);
    EXPECT_EQ(drv.submit(cmd), sdk::motor::SendResult::Queued);
    EXPECT_EQ(ctx.duty, 800U);
    EXPECT_FALSE(ctx.forward); /* inverted */

    /* 超过 50ms 未收到新指令，看门狗切断输出 */
    drv.poll(70U);
    EXPECT_EQ(drv.controlState(), sdk::motor::ControlState::Fault);
    EXPECT_FALSE(ctx.enabled);
    EXPECT_EQ(ctx.duty, 0U);
}

/* ==================== 4. NtcSensor Tests ==================== */
struct FakeTempCtx {
    uint16_t raw_adc{2048U};
    bool     ok{true};
};

bool fakeTempRead(void* ctx, uint16_t* out)
{
    auto* c = static_cast<FakeTempCtx*>(ctx);
    if (!c->ok) {
        return false;
    }
    *out = c->raw_adc;
    return true;
}

TEST(NtcSensorTest, Converts25CAndTriggersThermalProtection)
{
    FakeTempCtx                      ctx{};
    const TempHwOps_t                ops{nullptr, fakeTempRead};
    sdk::temperature::NtcSensorConfig cfg{};
    cfg.kalman_q = 1.0f;
    cfg.kalman_r = 0.01f; /* 快速收敛便于单测 */

    sdk::temperature::NtcSensor ntc(ops, &ctx, cfg);
    ASSERT_TRUE(ntc.init());

    /* R_ntc = R_pullup -> ADC ≈ 2048 -> 25°C */
    ctx.raw_adc = 2048U;
    ASSERT_TRUE(ntc.sample());
    EXPECT_NEAR(ntc.temperatureDegC(), 25.0f, 1.0f);
    EXPECT_EQ(ntc.thermalLevel(), sdk::temperature::ThermalLevel::Normal);

    /* 高温时 NTC 阻值大幅下降 -> ADC 变小（例如 ~380 对应 > 90°C） */
    ctx.raw_adc = 380U;
    for (int i = 0; i < 10; ++i) {
        ASSERT_TRUE(ntc.sample());
    }
    EXPECT_GT(ntc.temperatureDegC(), 85.0f);
    EXPECT_EQ(ntc.thermalLevel(), sdk::temperature::ThermalLevel::Cutoff);
}

/* ==================== 5. PwmFan & RgbLed Tests ==================== */
struct FakeFanCtx {
    uint16_t duty{0U};
};
void fakeFanDuty(void* ctx, uint16_t d) { static_cast<FakeFanCtx*>(ctx)->duty = d; }

TEST(PwmFanTest, ScalesLinearlyAndFailsSafeOnNaN)
{
    FakeFanCtx               ctx{};
    const PwmFanHwOps_t      ops{nullptr, fakeFanDuty};
    sdk::periph::PwmFanConfig cfg{};
    cfg.min_duty_permille = 200U;
    cfg.max_duty_permille = 1000U;
    cfg.temp_low_deg_c    = 30.0f;
    cfg.temp_high_deg_c   = 70.0f;

    sdk::periph::PwmFan fan(ops, &ctx, cfg);
    ASSERT_TRUE(fan.init());
    EXPECT_EQ(ctx.duty, 200U);

    EXPECT_EQ(fan.updateByTemperature(50.0f), 600U);
    EXPECT_EQ(fan.updateByTemperature(std::numeric_limits<float>::quiet_NaN()), 1000U);
}

struct FakeRgbCtx {
    bool r{false};
    bool g{false};
    bool b{false};
};
void fakeRgbSet(void* ctx, bool r, bool g, bool b)
{
    auto* c = static_cast<FakeRgbCtx*>(ctx);
    c->r    = r;
    c->g    = g;
    c->b    = b;
}

TEST(RgbLedTest, MapsColorsToChannels)
{
    FakeRgbCtx          ctx{};
    const RgbLedHwOps_t ops{fakeRgbSet};
    sdk::periph::RgbLed led(ops, &ctx);

    ASSERT_TRUE(led.setColor(sdk::periph::RgbColor::Yellow));
    EXPECT_TRUE(ctx.r);
    EXPECT_TRUE(ctx.g);
    EXPECT_FALSE(ctx.b);

    ASSERT_TRUE(led.setColor(sdk::periph::RgbColor::Off));
    EXPECT_FALSE(ctx.r);
    EXPECT_FALSE(ctx.g);
    EXPECT_FALSE(ctx.b);
}

} // namespace
