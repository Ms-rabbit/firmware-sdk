/*!
    \file       comm_hub.hpp
    \brief      通用表驱动帧路由与优先级发送中心 (C++17, 纯机制无业务/无总线耦合)
*/
#pragma once

#include <cstddef>
#include <cstdint>

namespace plat::comm {

/*! \brief 协议与总线无关的通用帧容器 */
struct Frame {
    static constexpr uint8_t kMaxData = 64U;

    uint32_t id{0U};
    uint8_t  len{0U};
    uint8_t  flags{0U}; /*!< 由具体 Transport / 协议层解释的透传标志位 */
    uint8_t  data[kMaxData]{};
};

/*! \brief 接收业务处理器接口 */
class IRxHandler {
public:
    virtual void onRx(const Frame& frame, uint32_t now_ms) = 0;

protected:
    ~IRxHandler() = default;
};

/*! \brief 发送业务通道接口 */
class ITxChannel {
public:
    virtual bool pollTx(uint32_t now_ms, Frame& out_frame) = 0;
    virtual void onTxDone(bool /*sent*/) {}

protected:
    ~ITxChannel() = default;
};

/*! \brief 接收路由表项：(frame.id & id_mask) == id_match 时命中 */
struct RxRoute {
    uint32_t    id_mask{0U};
    uint32_t    id_match{0U};
    uint8_t     allowed_modes{0xFFU};
    IRxHandler* handler{nullptr};
};

/*! \brief 发送调度表项：按数组下标从高优先级到低优先级扫描 */
struct TxSlot {
    uint8_t     allowed_modes{0xFFU};
    uint8_t     min_free_slots{0U};
    uint8_t     max_per_step{1U};
    uint8_t     policy{0U};
    ITxChannel* channel{nullptr};
};

/*! \brief 抽象底层传输口 */
class ITransport {
public:
    virtual bool    popRx(Frame& out_frame) = 0;
    virtual uint8_t txFreeSlots() const     = 0;
    virtual bool    pushTx(const Frame& frame,
                           uint8_t      policy,
                           ITxChannel*  source,
                           uint32_t     now_ms) = 0;

protected:
    ~ITransport() = default;
};

class CommHub final {
public:
    CommHub(ITransport&    transport,
            const RxRoute* rx_routes,
            std::size_t    rx_count,
            const TxSlot*  tx_slots,
            std::size_t    tx_count,
            uint8_t        max_rx_per_step = 8U) noexcept
        : transport_(transport),
          rx_routes_(rx_routes),
          rx_count_(rx_count),
          tx_slots_(tx_slots),
          tx_count_(tx_count),
          max_rx_per_step_(max_rx_per_step)
    {
    }

    CommHub(const CommHub&)            = delete;
    CommHub& operator=(const CommHub&) = delete;

    void    setMode(uint8_t mode) noexcept { mode_ = mode; }
    uint8_t mode() const noexcept          { return mode_; }

    void stepRx(uint32_t now_ms);
    void stepTx(uint32_t now_ms);
    void step(uint32_t now_ms)
    {
        stepRx(now_ms);
        stepTx(now_ms);
    }

private:
    void dispatchRx(const Frame& frame, uint32_t now_ms);

    ITransport&    transport_;
    const RxRoute* rx_routes_{nullptr};
    std::size_t    rx_count_{0U};
    const TxSlot*  tx_slots_{nullptr};
    std::size_t    tx_count_{0U};
    uint8_t        max_rx_per_step_{8U};
    uint8_t        mode_{0xFFU};
};

} // namespace plat::comm
