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
#include <vector>

namespace {

/* ==================== 1. Kth7823 Fake & Tests ==================== */
struct FakeKthCtx {
    uint16_t next_raw{16384U};
    bool transfer_ok{true};
};

bool fakeKthXfer(void *ctx, uint16_t, uint16_t *p_rx) {
    auto *c = static_cast<FakeKthCtx *>(ctx);
    if (!c->transfer_ok) {
        return false;
    }
    if (p_rx != nullptr) {
        *p_rx = c->next_raw;
    }
    return true;
}

TEST(Kth7823Test, ReadsNormalizedAngleAndDetectsPowerOnDisconnect) {
    FakeKthCtx ctx{};
    const Kth7823HwOps_t ops{nullptr, fakeKthXfer};
    sdk::encoder::Kth7823Config cfg{};
    cfg.zero_offset_lsb = 16384U; /* 90 deg */
    cfg.fault_threshold = 3U;

    sdk::encoder::Kth7823 enc(ops, &ctx, cfg);
    ASSERT_TRUE(enc.init());
    /* 尚未获得有效采样前，绝不应误报在线 */
    EXPECT_FALSE(enc.isOnline());

    /* 上电即断线（持续 0xFFFF）应触发 Disconnect 且保持离线 */
    ctx.next_raw = 0xFFFFU;
    enc.poll(1U);
    enc.poll(2U);
    enc.poll(3U);
    EXPECT_FALSE(enc.isOnline());
    EXPECT_NE(enc.faultMask() & static_cast<uint8_t>(sdk::encoder::Kth7823Fault::Disconnect), 0U);

    /* 恢复有效采样后应上线并正确输出相对角 */
    ctx.next_raw = 32768U; /* 180 deg -> +90 deg relative */
    enc.poll(10U);
    sdk::encoder::EncoderReading rd{};
    ASSERT_TRUE(enc.read(rd));
    EXPECT_NEAR(enc.angleDeg(), 90.0f, 0.1f);
    EXPECT_TRUE(enc.isOnline());
}

/* ==================== 2. Tmc6460 Fake & Tests ==================== */
struct FakeTmcCtx {
    std::unordered_map<uint16_t, uint32_t> regs;
    bool spi_ok{true};
    bool enable_pin{false};
};

bool fakeTmcSpi(void *ctx, uint8_t *buf, size_t len) {
    auto *c = static_cast<FakeTmcCtx *>(ctx);
    if (!c->spi_ok || len != 6U) {
        return false;
    }
    const bool is_write = (buf[0] & 0x80U) != 0U;
    const uint16_t addr =
        static_cast<uint16_t>((static_cast<uint16_t>(buf[0] & 0x7FU) << 8U) | buf[1]);
    if (is_write) {
        const uint32_t val = (static_cast<uint32_t>(buf[2]) << 24U) |
                             (static_cast<uint32_t>(buf[3]) << 16U) |
                             (static_cast<uint32_t>(buf[4]) << 8U) | static_cast<uint32_t>(buf[5]);
        c->regs[addr] = val;
    } else {
        const uint32_t val = c->regs[addr];
        buf[2] = static_cast<uint8_t>((val >> 24U) & 0xFFU);
        buf[3] = static_cast<uint8_t>((val >> 16U) & 0xFFU);
        buf[4] = static_cast<uint8_t>((val >> 8U) & 0xFFU);
        buf[5] = static_cast<uint8_t>(val & 0xFFU);
    }
    return true;
}

void fakeTmcEnable(void *ctx, bool en) {
    static_cast<FakeTmcCtx *>(ctx)->enable_pin = en;
}

TEST(Tmc6460MotorDriverTest, InitRegsScalesUnitsAndDetectsStatusFault) {
    FakeTmcCtx ctx{};
    ctx.regs[sdk::motor::tmc6460_reg::kChipId] = 0x64600001U;
    ctx.regs[sdk::motor::tmc6460_reg::kFocActualPos] = 100U;
    ctx.regs[sdk::motor::tmc6460_reg::kFocActualVel] = 200U;
    ctx.regs[sdk::motor::tmc6460_reg::kFocActualCurr] = 50U;
    ctx.regs[sdk::motor::tmc6460_reg::kStatusFlags] = 0U;

    static constexpr sdk::motor::Tmc6460RegWrite kInitSeq[] = {
        {0x0010U, 0x00000007U}, /* 示例：极对数寄存器 */
    };

    const Tmc6460HwOps_t ops{nullptr, fakeTmcSpi, fakeTmcEnable, nullptr};
    sdk::motor::Tmc6460Config cfg{};
    cfg.expected_chip_id = 0x64600001U;
    cfg.max_current_ma = 1000;
    cfg.pos_scale_urad_per_count = 10.0f;
    cfg.vel_scale_urad_s_per_count = 5.0f;
    cfg.curr_scale_ma_per_count = 2.0f;
    cfg.fault_status_mask = 0x0000000FU;
    cfg.init_regs = kInitSeq;
    cfg.init_reg_count = 1U;

    sdk::motor::Tmc6460MotorDriver drv(ops, &ctx, cfg);
    ASSERT_EQ(drv.init(), sdk::motor::InitResult::Success);
    EXPECT_EQ(ctx.regs[0x0010U], 0x00000007U);
    EXPECT_EQ(drv.enable(), sdk::motor::SendResult::Queued);

    sdk::motor::Command cmd{};
    cmd.mode = sdk::motor::ControlMode::Current;
    cmd.current_ma = 2500; /* 限幅 1000mA / (2 mA/count) = 500 counts */
    EXPECT_EQ(drv.submit(cmd), sdk::motor::SendResult::Queued);
    EXPECT_EQ(ctx.regs[sdk::motor::tmc6460_reg::kFocTargetCurr], 500U);

    drv.poll(100U);
    sdk::motor::MotorState st{};
    ASSERT_TRUE(drv.readState(st));
    EXPECT_EQ(st.angle_urad, 1000);
    EXPECT_EQ(st.velocity_urad_s, 1000);
    EXPECT_EQ(st.current_ma, 100);

    /* 芯片状态寄存器置位过流/过温故障 -> 自动锁存 Fault 并关闭使能脚 */
    ctx.regs[sdk::motor::tmc6460_reg::kStatusFlags] = 0x00000004U;
    drv.poll(110U);
    EXPECT_EQ(drv.controlState(), sdk::motor::ControlState::Fault);
    EXPECT_FALSE(ctx.enable_pin);
    EXPECT_EQ(drv.statusFlags(), 0x00000004U);
}

/* ==================== 3. PwmMotorDriver Fake & Tests ==================== */
struct FakePwmCtx {
    bool enabled{false};
    bool forward{true};
    uint16_t duty{0U};
    uint32_t brake_calls{0U};
    std::vector<uint16_t> duty_history;
};

void fakePwmEn(void *ctx, bool en) {
    static_cast<FakePwmCtx *>(ctx)->enabled = en;
}
void fakePwmDir(void *ctx, bool fwd) {
    static_cast<FakePwmCtx *>(ctx)->forward = fwd;
}
void fakePwmDuty(void *ctx, uint16_t d) {
    auto *c = static_cast<FakePwmCtx *>(ctx);
    c->duty = d;
    c->duty_history.push_back(d);
}
void fakePwmBrake(void *ctx) {
    static_cast<FakePwmCtx *>(ctx)->brake_calls++;
}

TEST(PwmMotorDriverTest, RejectsUnsupportedModesZeroesBeforeReversalAndBrakesOnStop) {
    FakePwmCtx ctx{};
    const PwmMotorHwOps_t ops{nullptr, fakePwmEn, fakePwmDir, fakePwmDuty, fakePwmBrake};
    sdk::motor::PwmMotorConfig cfg{};
    cfg.max_duty_permille = 800U;
    cfg.full_scale_cmd = 1000;
    cfg.invert_direction = true;
    cfg.watchdog_timeout_ms = 50U;

    sdk::motor::PwmMotorDriver drv(ops, &ctx, cfg);
    ASSERT_EQ(drv.init(), sdk::motor::InitResult::Success);
    ASSERT_EQ(drv.enable(), sdk::motor::SendResult::Queued);

    /* 不支持的 Position/Velocity 模式必须拒绝 */
    sdk::motor::Command bad_cmd{};
    bad_cmd.mode = sdk::motor::ControlMode::Position;
    bad_cmd.position_urad = 500;
    EXPECT_EQ(drv.submit(bad_cmd), sdk::motor::SendResult::ParamError);

    sdk::motor::Command cmd{};
    cmd.mode = sdk::motor::ControlMode::Current;
    cmd.current_ma = 950;
    drv.poll(10U);
    EXPECT_EQ(drv.submit(cmd), sdk::motor::SendResult::Queued);
    EXPECT_EQ(ctx.duty, 800U);
    EXPECT_FALSE(ctx.forward);

    /* 不伪造实测电流反馈 */
    sdk::motor::MotorState st{};
    ASSERT_TRUE(drv.readState(st));
    EXPECT_EQ(st.current_ma, 0);

    /* 换向时必须先写 0 占空比再给反向占空比 */
    ctx.duty_history.clear();
    cmd.current_ma = -400;
    EXPECT_EQ(drv.submit(cmd), sdk::motor::SendResult::Queued);
    ASSERT_GE(ctx.duty_history.size(), 2U);
    EXPECT_EQ(ctx.duty_history[0], 0U);
    EXPECT_EQ(ctx.duty_history[1], 400U);
    EXPECT_TRUE(ctx.forward);

    /* stop() 调用可选主动刹车回调 */
    EXPECT_EQ(drv.stop(), sdk::motor::SendResult::Queued);
    EXPECT_EQ(ctx.brake_calls, 1U);
}

/* ==================== 4. NtcSensor Tests ==================== */
struct FakeTempCtx {
    uint16_t raw_adc{2048U};
    bool ok{true};
};

bool fakeTempRead(void *ctx, uint16_t *out) {
    auto *c = static_cast<FakeTempCtx *>(ctx);
    if (!c->ok) {
        return false;
    }
    *out = c->raw_adc;
    return true;
}

TEST(NtcSensorTest, SupportsBothDividerTopologiesAndThermalProtection) {
    FakeTempCtx ctx{};
    const TempHwOps_t ops{nullptr, fakeTempRead};

    /* 1. NtcToGnd 拓扑 */
    sdk::temperature::NtcSensorConfig cfg{};
    cfg.topology = sdk::temperature::NtcDividerTopology::NtcToGnd;
    cfg.enable_kalman = false;
    sdk::temperature::NtcSensor ntc_gnd(ops, &ctx, cfg);
    ASSERT_TRUE(ntc_gnd.init());

    ctx.raw_adc = 2048U;
    ASSERT_TRUE(ntc_gnd.sample());
    EXPECT_NEAR(ntc_gnd.temperatureDegC(), 25.0f, 1.0f);
    EXPECT_EQ(ntc_gnd.thermalLevel(), sdk::temperature::ThermalLevel::Normal);

    ctx.raw_adc = 380U; /* NtcToGnd 高温低 ADC */
    ASSERT_TRUE(ntc_gnd.sample());
    EXPECT_GT(ntc_gnd.temperatureDegC(), 85.0f);
    EXPECT_EQ(ntc_gnd.thermalLevel(), sdk::temperature::ThermalLevel::Cutoff);

    /* 2. NtcToVcc 拓扑（高温时 ADC 变大） */
    cfg.topology = sdk::temperature::NtcDividerTopology::NtcToVcc;
    sdk::temperature::NtcSensor ntc_vcc(ops, &ctx, cfg);
    ASSERT_TRUE(ntc_vcc.init());
    ctx.raw_adc = 3715U;
    ASSERT_TRUE(ntc_vcc.sample());
    EXPECT_GT(ntc_vcc.temperatureDegC(), 85.0f);
}

/* ==================== 5. PwmFan & RgbLed Tests ==================== */
struct FakeFanCtx {
    uint16_t duty{0U};
};
void fakeFanDuty(void *ctx, uint16_t d) {
    static_cast<FakeFanCtx *>(ctx)->duty = d;
}

TEST(PwmFanTest, SupportsZeroDutyStopHysteresisAndNaNFailsafe) {
    FakeFanCtx ctx{};
    const PwmFanHwOps_t ops{nullptr, fakeFanDuty};
    sdk::periph::PwmFanConfig cfg{};
    cfg.min_duty_permille = 200U;
    cfg.max_duty_permille = 1000U;
    cfg.temp_low_deg_c = 30.0f;
    cfg.temp_high_deg_c = 70.0f;
    cfg.hysteresis_deg_c = 3.0f;
    cfg.stop_below_temp_low = true;

    sdk::periph::PwmFan fan(ops, &ctx, cfg);
    ASSERT_TRUE(fan.init());
    EXPECT_EQ(ctx.duty, 0U);

    /* 低于启动温度保持停转 */
    EXPECT_EQ(fan.updateByTemperature(29.0f), 0U);
    /* 达到 50°C 启动并线性调速 */
    EXPECT_EQ(fan.updateByTemperature(50.0f), 600U);
    /* 回落到 29°C 仍在迟滞带 (27..30) 内，保持最低运行占空比不抖动停机 */
    EXPECT_EQ(fan.updateByTemperature(29.0f), 200U);
    /* 降到 27°C 以下彻底停转 */
    EXPECT_EQ(fan.updateByTemperature(26.5f), 0U);
    /* 显式 setDutyPermille(0) 与 stop() 可停转 */
    fan.setDutyPermille(500U);
    EXPECT_EQ(ctx.duty, 500U);
    fan.setDutyPermille(0U);
    EXPECT_EQ(ctx.duty, 0U);
    /* NaN 兜底满速 */
    EXPECT_EQ(fan.updateByTemperature(std::numeric_limits<float>::quiet_NaN()), 1000U);
}

struct FakeRgbCtx {
    bool r{false};
    bool g{false};
    bool b{false};
};
void fakeRgbSet(void *ctx, bool r, bool g, bool b) {
    auto *c = static_cast<FakeRgbCtx *>(ctx);
    c->r = r;
    c->g = g;
    c->b = b;
}

TEST(RgbLedTest, MapsColorsToChannels) {
    FakeRgbCtx ctx{};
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

}  // namespace
