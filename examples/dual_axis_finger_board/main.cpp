/*!
    \file       main.cpp
    \brief      端到端双轴灵巧手板卡集成示例（Layer 1 + Layer 2 全链路闭环示范）
    \details    本文件示范如何在 Layer 3 板卡工程中按“零全局实例、零堆、零异常、零 RTTI”原则
                组装 firmware-sdk 的全部核心模块：
                  - 通信链路：plat::bus(can_bus) -> plat::comm(CanFdTransport + CommHub + SessionLease)
                              -> 自定义极简示例线协议（演示 SDK 彻底协议无关）
                  - 轴 0（双编码器轴）：UartBus_t -> sdk::motor::GaiaMotorDriver + sdk::encoder::Ma600
                              -> sdk::motion::JointActuator (use_external_encoder = true)
                  - 轴 1（纯电机轴）  ：UartBus_t -> sdk::motor::GaiaMotorDriver
                              -> sdk::motion::JointActuator (use_external_encoder = false)
                  - 力传感阵列        ：sdk::strain::StrainBridge<2>（电桥二分调零 + 1D 标量卡尔曼）
                  - 跨任务无锁快照    ：plat::sync::SeqLock<BoardTelemetry>

                可直接作为单指板、双自由度指板或掌板的接线模板，并作为 CTest 跨模块回归门禁运行。
*/

#include "plat/base/byte_order.h"
#include "plat/bus/can_bus_hw.h"
#include "plat/bus/uart_bus.h"
#include "plat/comm/can_fd_transport.hpp"
#include "plat/comm/comm_hub.hpp"
#include "plat/comm/session_lease.hpp"
#include "plat/container/static_ring_queue.hpp"
#include "plat/sync/seq_lock.hpp"

#include "sdk/encoder/ma600.hpp"
#include "sdk/motion/joint_actuator.hpp"
#include "sdk/motor/gaia_motor_driver.hpp"
#include "sdk/strain/strain_bridge.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {

constexpr uint8_t  kBoardNodeId   = 4U;
constexpr uint32_t kSessionId     = 0x20260001U;
constexpr uint32_t kSessionNonce  = 0xCAFE1234U;
constexpr float    kAxis0Gear     = 2.0f; /* 双编码器轴减速比（示例便于单圈/多圈直观观测） */
constexpr float    kAxis1Gear     = 3.0f; /* 纯电机轴减速比 */
constexpr int32_t  kAxis0InitEnc  = 16384; /* MA600 初始 90 deg 对应 LSB */

/* =========================================================================
 * 第一部分：模拟板级外设胶水（实际板卡替换为 GD32 / STM32 BSP 寄存器操作）
 * 全部严格遵循“const *_HwOps_t 函数表 + void *ctx 零全局状态”契约。
 * ========================================================================= */

struct SimCanHw final {
    plat::container::StaticRingQueue<CanBusFrame_t, 16U> rx_q{};
    plat::container::StaticRingQueue<CanBusFrame_t, 16U> tx_q{};
    bool                                                 tx_done{false};

    static uint32_t opGetClockHz(void*) noexcept { return 80000000U; }
    static void     opArmRx(void*) noexcept {}

    static bool opPollRx(void* ctx, CanBusFrame_t* out, bool* out_overrun, bool* out_remote) noexcept
    {
        auto* self   = static_cast<SimCanHw*>(ctx);
        *out_overrun = false;
        *out_remote  = false;
        return self->rx_q.pop(*out);
    }

    static void opSubmitTx(void* ctx, const CanBusFrame_t* frame) noexcept
    {
        auto* self = static_cast<SimCanHw*>(ctx);
        (void)self->tx_q.push(*frame);
        self->tx_done = true;
    }

    static bool opIsTxComplete(void* ctx, bool* out_aborted) noexcept
    {
        auto* self   = static_cast<SimCanHw*>(ctx);
        *out_aborted = false;
        if (!self->tx_done)
        {
            return false;
        }
        self->tx_done = false;
        return true;
    }

    static void opClearTxInactive(void* ctx) noexcept { static_cast<SimCanHw*>(ctx)->tx_done = false; }
    static void opAbortTx(void* ctx) noexcept { static_cast<SimCanHw*>(ctx)->tx_done = false; }
    static bool opIsBusOff(void*) noexcept { return false; }
    static void opGetErrorRegs(void*, uint32_t* s, uint32_t* c) noexcept
    {
        *s = 0U;
        *c = 0U;
    }

    static constexpr CanHwOps_t kOps = {
        &SimCanHw::opGetClockHz,
        &SimCanHw::opArmRx,
        &SimCanHw::opPollRx,
        &SimCanHw::opSubmitTx,
        &SimCanHw::opIsTxComplete,
        &SimCanHw::opClearTxInactive,
        &SimCanHw::opAbortTx,
        &SimCanHw::opIsBusOff,
        &SimCanHw::opGetErrorRegs,
    };
};

struct SimUartMotorHw final {
    uint8_t* dma_rx_buf{nullptr};
    uint16_t dma_rx_size{0U};
    uint16_t dma_rx_cursor{0U};

    uint8_t  last_tx[32]{};
    uint16_t last_tx_len{0U};
    bool     has_pending_tx{false};
    bool     gap_timer_armed{false};

    /* 模拟 Gaia 伺服电机物理状态 */
    uint8_t  sim_fsm{0U};          /* 0=待机, 7=使能伺服中 */
    int16_t  sim_angle_q7{0};      /* 当前电机轴角 (deg * 128) */
    uint32_t set_ref_rx_count{0U}; /* 收到的有效位置指令帧计数 */

    void injectRxBytes(const uint8_t* data, uint16_t len) noexcept
    {
        if ((dma_rx_buf == nullptr) || (dma_rx_size == 0U))
        {
            return;
        }
        for (uint16_t i = 0U; i < len; ++i)
        {
            dma_rx_buf[dma_rx_cursor] = data[i];
            dma_rx_cursor             = static_cast<uint16_t>((dma_rx_cursor + 1U) % dma_rx_size);
        }
    }

    static void startGapTimer(void* ctx) noexcept
    {
        static_cast<SimUartMotorHw*>(ctx)->gap_timer_armed = true;
    }

    static bool opStartRxDma(void* ctx, uint8_t* buf, uint16_t size) noexcept
    {
        auto* self          = static_cast<SimUartMotorHw*>(ctx);
        self->dma_rx_buf    = buf;
        self->dma_rx_size   = size;
        self->dma_rx_cursor = 0U;
        return true;
    }

    static bool opStartTxDma(void* ctx, const uint8_t* data, uint16_t len) noexcept
    {
        auto* self = static_cast<SimUartMotorHw*>(ctx);
        if (len > sizeof(self->last_tx))
        {
            return false;
        }
        std::memcpy(self->last_tx, data, len);
        self->last_tx_len    = len;
        self->has_pending_tx = true;
        return true;
    }

    static bool     opIsWireTxComplete(void*) noexcept { return true; }
    static uint16_t opGetRxDmaCursor(void* ctx) noexcept { return static_cast<SimUartMotorHw*>(ctx)->dma_rx_cursor; }

    static constexpr UartHwOps_t kOps = {
        &SimUartMotorHw::opStartRxDma,
        &SimUartMotorHw::opStartTxDma,
        &SimUartMotorHw::opIsWireTxComplete,
        &SimUartMotorHw::opGetRxDmaCursor,
    };
};

struct SimMa600Hw final {
    uint16_t physical_lsb{static_cast<uint16_t>(kAxis0InitEnc)};
    uint8_t  regs[32]{};
    uint8_t  pending_reg{0U};
    uint8_t  pending_op{0U}; /* 0=None, 1=ReadResp, 2=WritePayload, 3=WriteEcho */
    uint8_t  pending_echo{0U};

    SimMa600Hw() noexcept
    {
        regs[sdk::encoder::ma600_reg::kPid]      = sdk::encoder::ma600_reg::kExpectedPid;
        regs[sdk::encoder::ma600_reg::kRegmapId] = 0x05U;
        regs[sdk::encoder::ma600_reg::kCtrlDiag] = 0x80U;
    }

    uint16_t currentAngleLsb() const noexcept
    {
        const uint8_t ctrl = regs[sdk::encoder::ma600_reg::kCtrlDiag];
        if ((ctrl & sdk::encoder::ma600_reg::kCtrl28FtmMask) == sdk::encoder::ma600_reg::kCtrl28Ftm90Deg)
        {
            return 16384U; /* FTM 90 deg 自检响应 */
        }
        return physical_lsb;
    }

    static bool opInit(void*) noexcept { return true; }
    static void opSetCs(void*, bool) noexcept {}
    static void opDelayUs(void*, uint32_t) noexcept {}

    static bool opTransferU16(void* ctx, uint16_t tx_val, uint16_t* p_rx) noexcept
    {
        auto*    self = static_cast<SimMa600Hw*>(ctx);
        uint16_t rx   = self->currentAngleLsb();

        if (self->pending_op == 1U)
        {
            rx               = static_cast<uint16_t>(self->regs[self->pending_reg]);
            self->pending_op = 0U;
        }
        else if (self->pending_op == 2U)
        {
            const uint8_t reg   = static_cast<uint8_t>((tx_val >> 8U) & 0x1FU);
            const uint8_t value = static_cast<uint8_t>(tx_val & 0xFFU);
            self->regs[reg]     = value;
            self->pending_echo  = value;
            self->pending_op    = 3U;
            if (p_rx != nullptr)
            {
                *p_rx = rx;
            }
            return true;
        }
        else if (self->pending_op == 3U)
        {
            rx               = static_cast<uint16_t>(self->pending_echo);
            self->pending_op = 0U;
        }

        if (tx_val == 0xEA54U)
        {
            self->pending_op = 2U;
        }
        else if ((tx_val & 0xFF00U) == 0xD200U)
        {
            self->pending_reg = static_cast<uint8_t>(tx_val & 0x1FU);
            self->pending_op  = 1U;
        }

        if (p_rx != nullptr)
        {
            *p_rx = rx;
        }
        return true;
    }

    static constexpr Ma600HwOps_t kOps = {
        &SimMa600Hw::opInit,
        &SimMa600Hw::opSetCs,
        &SimMa600Hw::opDelayUs,
        &SimMa600Hw::opTransferU16,
        nullptr,
        nullptr,
    };
};

struct SimStrainHw final {
    int32_t  base_adc[2]{2600, 1700}; /* 未受载时的静态电桥失调 */
    uint16_t dac_bias[2]{2048U, 2048U};
    int32_t  external_load_lsb[2]{0, 0}; /* 模拟外力引起的应变变化 */

    static bool opInit(void*) noexcept { return true; }
    static void opDelayMs(void*, uint32_t) noexcept {}

    static bool opGetRawAdc(void* ctx, uint8_t ch, uint16_t* out_adc) noexcept
    {
        auto* self = static_cast<SimStrainHw*>(ctx);
        if ((ch >= 2U) || (out_adc == nullptr))
        {
            return false;
        }
        int32_t val = self->base_adc[ch] - (static_cast<int32_t>(self->dac_bias[ch]) - 2048) +
                      self->external_load_lsb[ch];
        if (val < 0)
        {
            val = 0;
        }
        else if (val > 4095)
        {
            val = 4095;
        }
        *out_adc = static_cast<uint16_t>(val);
        return true;
    }

    static bool opSetDacBias(void* ctx, uint8_t ch, uint16_t bias) noexcept
    {
        auto* self = static_cast<SimStrainHw*>(ctx);
        if (ch >= 2U)
        {
            return false;
        }
        self->dac_bias[ch] = bias;
        return true;
    }

    static constexpr StrainHwOps_t kOps = {
        &SimStrainHw::opInit,
        &SimStrainHw::opGetRawAdc,
        &SimStrainHw::opSetDacBias,
        &SimStrainHw::opDelayMs,
    };
};

/* =========================================================================
 * 第二部分：跨任务快照与通信帧桥接工具（板卡 Layer 3 业务装配）
 * ========================================================================= */

struct BoardTelemetry {
    sdk::motion::JointState   axis0{};
    sdk::motion::JointState   axis1{};
    sdk::strain::StrainReading strain[2]{};
    uint32_t                  timestamp_ms{0U};
};

/* 极简示例 CAN-FD 线协议（仅用于本 Demo 演练 plat::comm 与运控/传感链路，不依赖外部上位机协议） */
constexpr uint32_t kDemoIdSessionOpen = 0x100U | kBoardNodeId;
constexpr uint32_t kDemoIdSessionResp = 0x180U | kBoardNodeId;
constexpr uint32_t kDemoIdSetpoint    = 0x200U | kBoardNodeId;
constexpr uint32_t kDemoIdMotorFb     = 0x300U | kBoardNodeId;
constexpr uint32_t kDemoIdStrainFb    = 0x380U | kBoardNodeId;

plat::comm::Frame makeDemoFrame(uint32_t id, uint8_t len) noexcept
{
    plat::comm::Frame out{};
    out.id    = id;
    out.len   = len;
    out.flags = plat::comm::CanFrameFlag::FdExtBrs;
    return out;
}

/* =========================================================================
 * 第三部分：双轴灵巧手板卡对象（示范零全局实例的完整装配）
 * ========================================================================= */

class DualAxisFingerBoard final : public plat::comm::IRxHandler, public plat::comm::ITxChannel {
public:
    DualAxisFingerBoard(SimCanHw&       can_hw,
                        SimUartMotorHw& motor0_hw,
                        SimUartMotorHw& motor1_hw,
                        SimMa600Hw&     enc0_hw,
                        SimStrainHw&    strain_hw) noexcept
        : can_hw_(can_hw),
          motor0_hw_(motor0_hw),
          motor1_hw_(motor1_hw),
          enc0_hw_(enc0_hw),
          strain_hw_(strain_hw),
          transport_(SimCanHw::kOps, &can_hw_, kTxPolicies, 1U),
          hub_(transport_, rx_routes_, 1U, tx_slots_, 1U),
          motor0_(uart0_, &SimUartMotorHw::startGapTimer, &motor0_hw_, 1U),
          motor1_(uart1_, &SimUartMotorHw::startGapTimer, &motor1_hw_, 1U),
          encoder0_(SimMa600Hw::kOps, &enc0_hw_, /*self_test_delay_ms=*/0U),
          strain_(SimStrainHw::kOps, &strain_hw_, /*settle_delay_ms=*/0U),
          axis0_(motor0_, makeAxis0Config(), makeDefaultCtrlConfig()),
          axis1_(motor1_, makeAxis1Config(), makeDefaultCtrlConfig())
    {
        /* 路由表：将全部发往本节点的 CAN-FD 帧交给当前板卡处理器 */
        rx_routes_[0] = plat::comm::RxRoute{0x00000000U, 0x00000000U, 0xFFU, this};
        tx_slots_[0]  = plat::comm::TxSlot{0xFFU, 0U, 4U, 0U, this};
    }

    bool init() noexcept
    {
        if (!transport_.init())
        {
            return false;
        }

        const UartBus_Config_t u0_cfg = {&SimUartMotorHw::kOps, &motor0_hw_, 500000U, true};
        const UartBus_Config_t u1_cfg = {&SimUartMotorHw::kOps, &motor1_hw_, 500000U, true};
        if ((UartBus_Init(&uart0_, &u0_cfg) != UART_BUS_OK) || (UartBus_Start(&uart0_) != UART_BUS_OK) ||
            (UartBus_Init(&uart1_, &u1_cfg) != UART_BUS_OK) || (UartBus_Start(&uart1_) != UART_BUS_OK))
        {
            return false;
        }

        if ((motor0_.init() != sdk::motor::InitResult::Success) ||
            (motor1_.init() != sdk::motor::InitResult::Success))
        {
            return false;
        }
        motor0_.setWatchdogMs(100U);
        motor1_.setWatchdogMs(100U);

        if (!encoder0_.init())
        {
            return false;
        }

        /* 2 通道电桥自动二分调零 + 去皮 */
        if (!strain_.init(/*auto_calibrate=*/true))
        {
            return false;
        }
        strain_.tareAll();
        return true;
    }

    /* 1kHz 周期控制与通信总步进（真实板卡可拆分为 ControlTask 与 CommTask，通过 telemetry_lock_ 交互） */
    void step1ms(uint32_t now_ms) noexcept
    {
        /* 1. 通信接收与协议分发 */
        (void)transport_.service(now_ms);
        hub_.stepRx(now_ms);

        /* 2. 器件驱动服务：编码器 + 双路 Gaia 电机 + 2 通道应变片 */
        encoder0_.poll(now_ms);
        motor0_.poll(now_ms);
        motor1_.poll(now_ms);
        (void)strain_.pollRawSamples();
        strain_.update();

        /* 3. 双轴运动控制（轴 0 双编码器；轴 1 纯电机轴直接调便捷重载 tick(now_ms)） */
        sdk::encoder::EncoderReading enc0{};
        (void)encoder0_.read(enc0);
        axis0_.tick(now_ms, enc0);
        axis1_.tick(now_ms);

        /* 4. 经 SeqLock 无锁发布板级快照 */
        BoardTelemetry snap{};
        snap.axis0        = axis0_.state();
        snap.axis1        = axis1_.state();
        (void)strain_.readChannel(0U, snap.strain[0]);
        (void)strain_.readChannel(1U, snap.strain[1]);
        snap.timestamp_ms = now_ms;
        telemetry_lock_.publish(snap);

        /* 5. 通信发送调度 */
        hub_.stepTx(now_ms);
        (void)transport_.service(now_ms);
    }

    void requestTelemetryBurst() noexcept { pending_telemetry_burst_ = true; }

    /* plat::comm::IRxHandler：受理来自 CAN-FD 总线的示例业务帧 */
    void onRx(const plat::comm::Frame& frame, uint32_t now_ms) override
    {
        if ((frame.id == kDemoIdSessionOpen) && (frame.len == 12U))
        {
            const uint32_t session_id = ByteOrder_ReadLE32(frame.data + 0U);
            const uint32_t nonce      = ByteOrder_ReadLE32(frame.data + 4U);
            (void)session_.bind(session_id);
            session_.markConfigured();

            plat::comm::Frame resp = makeDemoFrame(kDemoIdSessionResp, 12U);
            ByteOrder_WriteLE32(resp.data + 0U, session_id);
            ByteOrder_WriteLE32(resp.data + 4U, nonce);
            resp.data[8] = 0U; /* OK */
            (void)tx_pending_.push(resp);
            return;
        }

        if ((frame.id == kDemoIdSetpoint) && (frame.len == 16U))
        {
            const uint32_t session_id  = ByteOrder_ReadLE32(frame.data + 0U);
            const uint16_t seq         = ByteOrder_ReadLE16(frame.data + 4U);
            const uint8_t  ch          = frame.data[6];
            const uint16_t validity_ms = ByteOrder_ReadLE16(frame.data + 8U);
            const int32_t  pos_urad    = static_cast<int32_t>(ByteOrder_ReadLE32(frame.data + 12U));
            if (!session_.isActiveFor(session_id))
            {
                return;
            }
            sdk::motion::JointCommand jc{};
            jc.mode          = sdk::motion::JointMode::Position;
            jc.position_urad = pos_urad;
            jc.deadline_ms   = (validity_ms == 0U) ? 0U : (now_ms + static_cast<uint32_t>(validity_ms));

            if (ch == 0U)
            {
                (void)axis0_.target(jc, seq, now_ms);
                last_seq_axis0_ = seq;
            }
            else if (ch == 1U)
            {
                (void)axis1_.target(jc, seq, now_ms);
                last_seq_axis1_ = seq;
            }
        }
    }

    /* plat::comm::ITxChannel：向 CommHub 提供待发应答/遥测帧 */
    bool pollTx(uint32_t /*now_ms*/, plat::comm::Frame& out_frame) override
    {
        if (tx_pending_.pop(out_frame))
        {
            return true;
        }
        if (!pending_telemetry_burst_ || !session_.canStream())
        {
            return false;
        }
        pending_telemetry_burst_ = false;

        BoardTelemetry snap{};
        telemetry_lock_.read(snap);

        enqueueMotorFeedback(0U, snap.axis0, last_seq_axis0_, snap.timestamp_ms);
        enqueueMotorFeedback(1U, snap.axis1, last_seq_axis1_, snap.timestamp_ms);
        enqueueStrainSample(0U, snap.strain[0], snap.timestamp_ms);
        return tx_pending_.pop(out_frame);
    }

    UartBus_t&                    uart0() noexcept { return uart0_; }
    UartBus_t&                    uart1() noexcept { return uart1_; }
    sdk::motor::GaiaMotorDriver&  motor0() noexcept { return motor0_; }
    sdk::motor::GaiaMotorDriver&  motor1() noexcept { return motor1_; }
    sdk::motion::JointActuator&   axis0() noexcept { return axis0_; }
    sdk::motion::JointActuator&   axis1() noexcept { return axis1_; }
    const plat::comm::SessionLease& session() const noexcept { return session_; }

private:
    static sdk::motion::JointConfig makeAxis0Config() noexcept
    {
        sdk::motion::JointConfig cfg{};
        cfg.direction               = 1;
        cfg.use_external_encoder    = true; /* 轴 0：双编码器闭环 */
        cfg.gear_ratio              = kAxis0Gear;
        cfg.encoder_full_scale_urad = 6283185;
        cfg.encoder_timeout_ms      = 50U;
        cfg.soft_min_urad           = sdk::motion::degToUrad(-45.0f);
        cfg.soft_max_urad           = sdk::motion::degToUrad(90.0f);
        return cfg;
    }

    static sdk::motion::JointConfig makeAxis1Config() noexcept
    {
        sdk::motion::JointConfig cfg{};
        cfg.direction            = -1;
        cfg.use_external_encoder = false; /* 轴 1：纯电机轴（无外部编码器） */
        cfg.gear_ratio           = kAxis1Gear;
        cfg.soft_min_urad        = sdk::motion::degToUrad(-60.0f);
        cfg.soft_max_urad        = sdk::motion::degToUrad(60.0f);
        return cfg;
    }

    static sdk::motion::JointControllerConfig makeDefaultCtrlConfig() noexcept
    {
        sdk::motion::JointControllerConfig cc{};
        cc.mode               = sdk::motion::JointControllerMode::PositionTrim;
        cc.kp                 = 0.20f;
        cc.ki                 = 0.50f;
        cc.kd                 = 0.0f;
        cc.max_slew_deg_per_s = 0.0f; /* 示例步进直接跟踪目标，便于短周期收敛验证 */
        cc.deadband_deg       = 0.05f;
        return cc;
    }

    void enqueueMotorFeedback(uint8_t                        ch,
                              const sdk::motion::JointState& st,
                              uint16_t                       applied_seq,
                              uint32_t                       now_ms) noexcept
    {
        plat::comm::Frame f = makeDemoFrame(kDemoIdMotorFb, 16U);
        f.data[0]           = ch;
        ByteOrder_WriteLE16(f.data + 2U, applied_seq);
        ByteOrder_WriteLE32(f.data + 4U, static_cast<uint32_t>(st.angle_urad));
        ByteOrder_WriteLE32(f.data + 8U, static_cast<uint32_t>(st.velocity_urad_s));
        ByteOrder_WriteLE32(f.data + 12U, now_ms);
        (void)tx_pending_.push(f);
    }

    void enqueueStrainSample(uint8_t ch, const sdk::strain::StrainReading& r, uint32_t now_ms) noexcept
    {
        plat::comm::Frame f = makeDemoFrame(kDemoIdStrainFb, 16U);
        f.data[0]           = ch;
        ByteOrder_WriteLE16(f.data + 2U, r.raw_lsb);
        ByteOrder_WriteLE32(f.data + 4U, static_cast<uint32_t>(static_cast<int32_t>(r.net_lsb)));
        ByteOrder_WriteLE32(f.data + 8U, static_cast<uint32_t>(r.filtered_lsb));
        ByteOrder_WriteLE32(f.data + 12U, now_ms);
        (void)tx_pending_.push(f);
    }

    static constexpr plat::comm::CanTxPolicy kTxPolicies[1] = {
        {100U, false, plat::comm::CanFrameFlag::FdExtBrs},
    };

    SimCanHw&       can_hw_;
    SimUartMotorHw& motor0_hw_;
    SimUartMotorHw& motor1_hw_;
    SimMa600Hw&     enc0_hw_;
    SimStrainHw&    strain_hw_;

    plat::comm::RxRoute         rx_routes_[1]{};
    plat::comm::TxSlot          tx_slots_[1]{};
    plat::comm::CanFdTransport  transport_;
    plat::comm::CommHub         hub_;
    plat::comm::SessionLease    session_{};

    UartBus_t                   uart0_{};
    UartBus_t                   uart1_{};
    sdk::motor::GaiaMotorDriver motor0_;
    sdk::motor::GaiaMotorDriver motor1_;
    sdk::encoder::Ma600         encoder0_;
    sdk::strain::StrainBridge<2U> strain_;
    sdk::motion::JointActuator  axis0_;
    sdk::motion::JointActuator  axis1_;

    plat::sync::SeqLock<BoardTelemetry>               telemetry_lock_{};
    plat::container::StaticRingQueue<plat::comm::Frame, 8U> tx_pending_{};
    uint16_t                                          last_seq_axis0_{0U};
    uint16_t                                          last_seq_axis1_{0U};
    bool                                              pending_telemetry_burst_{false};
};

/* =========================================================================
 * 第四部分：闭环物理仿真辅助（模拟 Gaia 电机响应 UART 指令并驱动机械角）
 * ========================================================================= */

void injectGaiaFrame(SimUartMotorHw& hw, UartBus_t& bus, uint8_t index, const uint8_t payload[8], uint32_t now_ms) noexcept
{
    uint8_t frame[20]{};
    frame[0] = sdk::motor::detail::gaia_protocol::kHeader0;
    frame[1] = sdk::motor::detail::gaia_protocol::kHeader1;
    frame[3] = 20U;
    frame[6] = index;
    std::memcpy(frame + 8U, payload, 8U);

    const uint16_t crc = sdk::motor::detail::gaia_protocol::calculateCrc(frame + 4U, 12U);
    ByteOrder_WriteLE16(frame + 16U, crc);

    hw.injectRxBytes(frame, 20U);
    UartBus_OnRxIdle_ISR(&bus, now_ms);
}

void injectGaiaInfo1(SimUartMotorHw& hw, UartBus_t& bus, uint32_t now_ms) noexcept
{
    uint8_t payload[8] = {hw.sim_fsm, 0U, 103U, 75U, 0U, 0U, 0x00U, 0x0CU};
    ByteOrder_WriteLE16(payload + 4U, static_cast<uint16_t>(hw.sim_angle_q7));
    injectGaiaFrame(hw, bus, 1U, payload, now_ms);
}

void stepSimMotorPlant(SimUartMotorHw&              hw,
                       UartBus_t&                   bus,
                       sdk::motor::GaiaMotorDriver& drv,
                       SimMa600Hw*                  coupled_enc,
                       float                        gear_ratio,
                       int32_t                      enc_zero_lsb,
                       int16_t                      motor_zero_q7,
                       uint32_t                     now_ms) noexcept
{
    if (hw.has_pending_tx)
    {
        hw.has_pending_tx = false;
        UartBus_OnTxComplete_ISR(&bus);
        if (hw.gap_timer_armed)
        {
            hw.gap_timer_armed = false;
            drv.handleDelayTimerElapsed();
        }

        if ((hw.last_tx_len == 20U) && (hw.last_tx[4] == 0xA0U))
        {
            if (hw.last_tx[9] == sdk::motor::gaia_reg::kInfo4)
            {
                uint8_t p[8] = {1U, 1U, 1U, 0U, 0U, 0U, 0U, 0U};
                ByteOrder_WriteLE16(p + 4U, 3000U);
                ByteOrder_WriteLE16(p + 6U, 500U);
                injectGaiaFrame(hw, bus, sdk::motor::gaia_reg::kInfo4, p, now_ms);
            }
            else if (hw.last_tx[9] == sdk::motor::gaia_reg::kInfo6)
            {
                uint8_t p[8] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
                ByteOrder_WriteLE16(p + 6U, 500U);
                injectGaiaFrame(hw, bus, sdk::motor::gaia_reg::kInfo6, p, now_ms);
            }
        }
        else if ((hw.last_tx_len == 20U) && (hw.last_tx[4] == 1U))
        {
            const uint8_t cmd = hw.last_tx[14];
            if (cmd == sdk::motor::detail::gaia_protocol::kCmdEnable)
            {
                hw.sim_fsm = 7U;
            }
            else if (cmd == sdk::motor::detail::gaia_protocol::kCmdDisable)
            {
                hw.sim_fsm = 0U;
            }
            else if (cmd == sdk::motor::detail::gaia_protocol::kCmdSetRef)
            {
                hw.sim_angle_q7 = ByteOrder_ReadLE16S(hw.last_tx + 8U);
                hw.set_ref_rx_count++;
                if (coupled_enc != nullptr)
                {
                    /* 同步联动外部磁编码器物理角（模拟理想机械耦合） */
                    const float motor_delta_deg =
                        static_cast<float>(hw.sim_angle_q7 - motor_zero_q7) / 128.0f;
                    const float joint_deg = motor_delta_deg / gear_ratio;
                    const int32_t delta_lsb =
                        static_cast<int32_t>(std::lround((joint_deg / 360.0f) * 65536.0f));
                    coupled_enc->physical_lsb = static_cast<uint16_t>((enc_zero_lsb + delta_lsb) & 0xFFFF);
                }
            }
        }
    }
    injectGaiaInfo1(hw, bus, now_ms);
}

bool sendHostCanFrame(SimCanHw& can_hw, const plat::comm::Frame& frame) noexcept
{
    CanBusFrame_t cf{};
    cf.id  = frame.id;
    cf.dlc = plat::comm::CanFdTransport::lenToDlc(frame.len);
    cf.len = frame.len;
    cf.ext = 1U;
    cf.fdf = 1U;
    cf.brs = 1U;
    std::memcpy(cf.data, frame.data, frame.len);
    return can_hw.rx_q.push(cf);
}

bool popHostCanFrame(SimCanHw& can_hw, plat::comm::Frame& out_frame) noexcept
{
    CanBusFrame_t cf{};
    if (!can_hw.tx_q.pop(cf))
    {
        return false;
    }
    out_frame       = plat::comm::Frame{};
    out_frame.id    = cf.id;
    out_frame.len   = cf.len;
    out_frame.flags = plat::comm::CanFrameFlag::FdExtBrs;
    std::memcpy(out_frame.data, cf.data, cf.len);
    return true;
}

#define CHECK_OR_FAIL(cond, msg)                                                           \
    do                                                                                     \
    {                                                                                      \
        if (!(cond))                                                                       \
        {                                                                                  \
            std::fprintf(stderr, "[FAIL] line %d: %s\n", __LINE__, (msg));                 \
            return 1;                                                                      \
        }                                                                                  \
    } while (0)

} // namespace

int main()
{
    /* 1. 实例化模拟板级硬件与双轴板卡对象（全栈无任何全局静态实例） */
    SimCanHw            can_hw{};
    SimUartMotorHw      motor0_hw{};
    SimUartMotorHw      motor1_hw{};
    SimMa600Hw          enc0_hw{};
    SimStrainHw         strain_hw{};
    DualAxisFingerBoard board{can_hw, motor0_hw, motor1_hw, enc0_hw, strain_hw};

    motor0_hw.sim_angle_q7 = static_cast<int16_t>(10 * 128);  /* 电机 0 上电非零初始角 +10 deg */
    motor1_hw.sim_angle_q7 = static_cast<int16_t>(-20 * 128); /* 电机 1 上电非零初始角 -20 deg */

    CHECK_OR_FAIL(board.init(), "board.init() failed");

    uint32_t now_ms = 10U;
    auto     pumpBoard = [&](uint32_t ticks, int16_t m0_zero_q7) {
        for (uint32_t i = 0U; i < ticks; ++i)
        {
            stepSimMotorPlant(motor0_hw, board.uart0(), board.motor0(), &enc0_hw, kAxis0Gear, kAxis0InitEnc,
                              m0_zero_q7, now_ms);
            stepSimMotorPlant(motor1_hw, board.uart1(), board.motor1(), nullptr, kAxis1Gear, 0, 0, now_ms);
            board.step1ms(now_ms);
            now_ms += 2U;
        }
    };

    /* 2. 上位机发起会话握手（CAN-FD -> CommHub -> SessionLease -> 回发 SessionResp） */
    plat::comm::Frame open_req = makeDemoFrame(kDemoIdSessionOpen, 12U);
    ByteOrder_WriteLE32(open_req.data + 0U, kSessionId);
    ByteOrder_WriteLE32(open_req.data + 4U, kSessionNonce);
    CHECK_OR_FAIL(sendHostCanFrame(can_hw, open_req), "inject session open failed");

    pumpBoard(4U, motor0_hw.sim_angle_q7);
    CHECK_OR_FAIL(board.session().canStream(), "session lease should be active");

    plat::comm::Frame open_resp{};
    CHECK_OR_FAIL(popHostCanFrame(can_hw, open_resp), "missing session resp");
    CHECK_OR_FAIL((open_resp.id == kDemoIdSessionResp) && (open_resp.data[8] == 0U) &&
                      (ByteOrder_ReadLE32(open_resp.data + 4U) == kSessionNonce),
                  "unexpected session resp payload");

    /* 3. 双轴使能握手：走完 GaiaMotorDriver 使能协商进入 ControlState::Enabled */
    CHECK_OR_FAIL(board.axis0().enable() == sdk::motor::SendResult::Queued, "axis0 enable failed");
    CHECK_OR_FAIL(board.axis1().enable() == sdk::motor::SendResult::Queued, "axis1 enable failed");
    pumpBoard(16U, motor0_hw.sim_angle_q7);
    CHECK_OR_FAIL(board.axis0().controlState() == sdk::motor::ControlState::Enabled, "axis0 not Enabled");
    CHECK_OR_FAIL(board.axis1().controlState() == sdk::motor::ControlState::Enabled, "axis1 not Enabled");

    /* 验证未标定时默认以安全开环策略运行 */
    CHECK_OR_FAIL(board.axis0().lastControllerOutput().open_loop, "axis0 should run open-loop before calibration");
    CHECK_OR_FAIL(board.axis1().lastControllerOutput().open_loop, "axis1 should run open-loop before calibration");

    /* 4. 双轴在当前位置标零并转入闭环 */
    const int16_t axis0_zero_q7 = motor0_hw.sim_angle_q7;
    CHECK_OR_FAIL(board.axis0().calibrateZero(), "axis0 calibrateZero failed");
    CHECK_OR_FAIL(board.axis1().calibrateZero(), "axis1 calibrateZero failed");
    pumpBoard(4U, axis0_zero_q7);
    CHECK_OR_FAIL(!board.axis0().lastControllerOutput().open_loop, "axis0 should enter closed-loop after calibration");
    CHECK_OR_FAIL(!board.axis1().lastControllerOutput().open_loop, "axis1 should enter closed-loop after calibration");

    /* 5. 上位机通过 CAN-FD 下发双轴位置指令：轴 0 = +15 deg，轴 1 = -10 deg */
    auto makeSetpoint = [](uint8_t ch, uint16_t seq, float deg) {
        plat::comm::Frame f = makeDemoFrame(kDemoIdSetpoint, 16U);
        ByteOrder_WriteLE32(f.data + 0U, kSessionId);
        ByteOrder_WriteLE16(f.data + 4U, seq);
        f.data[6] = ch;
        ByteOrder_WriteLE16(f.data + 8U, 500U);
        ByteOrder_WriteLE32(f.data + 12U, static_cast<uint32_t>(sdk::motion::degToUrad(deg)));
        return f;
    };

    CHECK_OR_FAIL(sendHostCanFrame(can_hw, makeSetpoint(0U, 10U, 15.0f)), "inject axis0 setpoint failed");
    CHECK_OR_FAIL(sendHostCanFrame(can_hw, makeSetpoint(1U, 11U, -10.0f)), "inject axis1 setpoint failed");

    /* 模拟外力作用在应变片通道 0 上，触发卡尔曼滤波收敛 */
    strain_hw.external_load_lsb[0] = 300;
    pumpBoard(120U, axis0_zero_q7);

    CHECK_OR_FAIL(motor0_hw.set_ref_rx_count > 0U, "motor0 never received Gaia SetRef frame");
    CHECK_OR_FAIL(motor1_hw.set_ref_rx_count > 0U, "motor1 never received Gaia SetRef frame");

    /* 6. 触发遥测上报并在上位机侧反向解码验证全链路结果 */
    board.requestTelemetryBurst();
    pumpBoard(4U, axis0_zero_q7);

    bool    got_fb0    = false;
    bool    got_fb1    = false;
    bool    got_strain = false;
    int32_t fb0_urad   = 0;
    int32_t fb1_urad   = 0;
    int32_t strain_net = 0;

    plat::comm::Frame rx{};
    while (popHostCanFrame(can_hw, rx))
    {
        if (rx.id == kDemoIdMotorFb)
        {
            const int32_t pos = static_cast<int32_t>(ByteOrder_ReadLE32(rx.data + 4U));
            if (rx.data[0] == 0U)
            {
                got_fb0  = true;
                fb0_urad = pos;
            }
            else if (rx.data[0] == 1U)
            {
                got_fb1  = true;
                fb1_urad = pos;
            }
        }
        else if (rx.id == kDemoIdStrainFb)
        {
            got_strain = true;
            strain_net = static_cast<int32_t>(ByteOrder_ReadLE32(rx.data + 4U));
        }
    }

    CHECK_OR_FAIL(got_fb0 && got_fb1 && got_strain, "missing telemetry frames on CAN-FD bus");

    const float axis0_deg = sdk::motion::uradToDeg(fb0_urad);
    const float axis1_deg = sdk::motion::uradToDeg(fb1_urad);
    CHECK_OR_FAIL(std::fabs(axis0_deg - 15.0f) < 0.5f, "axis0 closed-loop position did not converge to +15 deg");
    CHECK_OR_FAIL(std::fabs(axis1_deg - (-10.0f)) < 0.5f, "axis1 pure-motor position did not converge to -10 deg");
    CHECK_OR_FAIL(strain_net > 200, "strain channel 0 Kalman filtered net value did not track load");

    std::printf("[PASS] Dual-axis finger board E2E complete: axis0=%.2f deg (dual-enc), "
                "axis1=%.2f deg (pure-motor), strain0_net=%d LSB\n",
                static_cast<double>(axis0_deg), static_cast<double>(axis1_deg), static_cast<int>(strain_net));
    return 0;
}
