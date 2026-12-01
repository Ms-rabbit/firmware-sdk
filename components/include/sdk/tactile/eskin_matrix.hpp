/*!
    \file       eskin_matrix.hpp
    \brief      多维度电子皮肤（行列扫描压力矩阵）纯 C++17 驱动类
    \details    1. 零库内全局实例、零动态分配：由板级按实际阵列维度实例化 ESkinMatrix<kRows, kCols>
                   并注入 ESkinHwOps_t + ctx，天然支持单板多片、不同尺寸矩阵（6x6 / 8x8 / 4x6 等）；
                2. 非模板基类 ESkinMatrixBase 承载全部扫描与滤波实现，避免多维度模板实例化代码膨胀；
                3. 浮点一阶 IIR 低通滤波：首帧直接以实测值初始化消除冷启动拖尾，输出四舍五入彻底消除
                   整型截断稳态死区；
                4. Ping-Pong 双缓冲 + 序列号一致性校验：ISR 写后台缓冲，整帧扫完原子翻页，任务层读取
                   整帧 100% 零撕裂，且与 sdk::finger_protocol 的 FP_TACTILE_BLOCK 天然对齐；
                5. 支持去皮（tare）与净值读取（readNetFrame），以及多实例独立的帧完成回调通知。
*/
#pragma once

#include "sdk/tactile/eskin_hw.h"
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace sdk::tactile {

/*! \brief 触觉矩阵单帧元信息 */
struct TactileFrameMeta {
    uint32_t frame_seq{0U};    /*!< 完整扫描帧递增序号（0 表示尚未完成首帧） */
    uint32_t timestamp_ms{0U}; /*!< 本帧完成时刻 (ms) */
    uint8_t  rows{0U};         /*!< 矩阵行数 */
    uint8_t  cols{0U};         /*!< 矩阵列数 */
    bool     tared{false};     /*!< 是否已执行过去皮基线标定 */
};

/*! \brief 设备无关的触觉压力矩阵抽象接口 */
class ITactileArray {
public:
    virtual ~ITactileArray() = default;

    virtual bool     init() noexcept                       = 0;
    virtual uint8_t  rows() const noexcept                 = 0;
    virtual uint8_t  cols() const noexcept                 = 0;
    virtual uint16_t elementCount() const noexcept         = 0;
    virtual uint32_t frameSequence() const noexcept        = 0;
    virtual bool     readFrame(uint16_t*         out_filtered,
                               std::size_t       max_len,
                               TactileFrameMeta* out_meta = nullptr) const noexcept = 0;
    virtual bool     readNetFrame(int16_t*          out_net,
                                  std::size_t       max_len,
                                  TactileFrameMeta* out_meta = nullptr) const noexcept = 0;
};

/*! \brief 整帧扫描完成回调签名（在 onSampleISR 上下文中触发，禁止耗时阻塞） */
using FrameReadyCallback = void (*)(void* ctx);

/*! \brief 非模板核心实现基类（单份代码体，由派生模板类提供静态零堆存储） */
class ESkinMatrixBase : public ITactileArray {
public:
    static constexpr float   kDefaultLpfAlpha = 0.3f;
    static constexpr uint8_t kMaxReadRetries  = 4U;

    ESkinMatrixBase(const ESkinMatrixBase&)            = delete;
    ESkinMatrixBase& operator=(const ESkinMatrixBase&) = delete;
    ESkinMatrixBase(ESkinMatrixBase&&)                 = delete;
    ESkinMatrixBase& operator=(ESkinMatrixBase&&)      = delete;

    /* 1. 生命周期与中断采样入口 */
    bool init() noexcept override;
    void reset() noexcept;

    /*! \brief 单点 ADC 采样完成入口（由板级 ADC/TIM 中断或轮询任务调用） */
    void onSampleISR(uint16_t raw_adc, uint32_t now_ms) noexcept;

    /* 2. 维度与只读状态查询 */
    uint8_t  rows() const noexcept override { return rows_; }
    uint8_t  cols() const noexcept override { return cols_; }
    uint16_t elementCount() const noexcept override { return count_; }
    bool     isInitialized() const noexcept { return initialized_; }
    uint32_t frameSequence() const noexcept override { return frame_seq_.load(std::memory_order_acquire); }
    bool     hasNewFrame(uint32_t last_seen_seq) const noexcept { return frameSequence() != last_seen_seq; }
    bool     isTared() const noexcept { return tared_; }

    /* 3. 零撕裂整帧读取（行优先平铺：index = row * cols + col） */
    bool readFrame(uint16_t*         out_filtered,
                   std::size_t       max_len,
                   TactileFrameMeta* out_meta = nullptr) const noexcept override;

    bool readRawFrame(uint16_t*         out_raw,
                      std::size_t       max_len,
                      TactileFrameMeta* out_meta = nullptr) const noexcept;

    bool readNetFrame(int16_t*          out_net,
                      std::size_t       max_len,
                      TactileFrameMeta* out_meta = nullptr) const noexcept override;

    /* 4. 单点便捷读取（基于最近完整发布帧） */
    uint16_t filteredAt(uint8_t row, uint8_t col) const noexcept;
    uint16_t rawAt(uint8_t row, uint8_t col) const noexcept;
    int16_t  netAt(uint8_t row, uint8_t col) const noexcept;

    /* 5. 滤波系数、去皮基线与帧完成回调配置 */
    bool  setLpfAlpha(float alpha) noexcept;
    float lpfAlpha() const noexcept;

    /*! \brief 以当前最新稳定滤波帧作为零点基线（首帧完成前返回 false） */
    bool tare() noexcept;
    void clearTare() noexcept;

    void setFrameReadyCallback(FrameReadyCallback cb, void* cb_ctx = nullptr) noexcept;

protected:
    ESkinMatrixBase(const ESkinHwOps_t& hw_ops,
                    void*               hw_ctx,
                    uint8_t             rows,
                    uint8_t             cols,
                    uint16_t*           raw_buf0,
                    uint16_t*           raw_buf1,
                    uint16_t*           filtered_buf0,
                    uint16_t*           filtered_buf1,
                    float*              lpf_state,
                    uint16_t*           baseline) noexcept;

    ~ESkinMatrixBase() noexcept override = default;

private:
    bool readBufferConsistent(uint16_t* const (&bufs)[2],
                              uint16_t*         out_data,
                              std::size_t       max_len,
                              TactileFrameMeta* out_meta) const noexcept;

    const ESkinHwOps_t& hw_;
    void*               ctx_{nullptr};
    uint8_t             rows_{0U};
    uint8_t             cols_{0U};
    uint16_t            count_{0U};

    uint16_t* raw_buf_[2]{nullptr, nullptr};
    uint16_t* filtered_buf_[2]{nullptr, nullptr};
    float*    lpf_state_{nullptr};
    uint16_t* baseline_{nullptr};

    uint32_t              frame_ts_ms_[2]{0U, 0U};
    std::atomic<uint32_t> frame_seq_{0U};
    std::atomic<uint32_t> lpf_alpha_bits_{0U};
    std::atomic<uint8_t>  front_idx_{0U};

    uint8_t            cur_row_{0U};
    uint8_t            cur_col_{0U};
    bool               initialized_{false};
    bool               first_frame_done_{false};
    bool               tared_{false};
    FrameReadyCallback frame_cb_{nullptr};
    void*              frame_cb_ctx_{nullptr};
};

/*! \brief 静态零堆电子皮肤矩阵实例模板（如 ESkinMatrix<6, 6>、ESkinMatrix<8, 8>） */
template <uint8_t kRows = 6U, uint8_t kCols = 6U>
class ESkinMatrix final : public ESkinMatrixBase {
    static_assert((kRows > 0U) && (kCols > 0U), "ESkinMatrix requires non-zero dimensions");
    static_assert((static_cast<uint32_t>(kRows) * static_cast<uint32_t>(kCols)) <= 1024U,
                  "ESkinMatrix element count exceeds 1024 safety limit");

public:
    static constexpr uint16_t kElementCount = static_cast<uint16_t>(kRows) * static_cast<uint16_t>(kCols);

    explicit ESkinMatrix(const ESkinHwOps_t& hw_ops, void* hw_ctx = nullptr) noexcept
        : ESkinMatrixBase(hw_ops,
                          hw_ctx,
                          kRows,
                          kCols,
                          raw_storage_[0],
                          raw_storage_[1],
                          filtered_storage_[0],
                          filtered_storage_[1],
                          lpf_storage_,
                          baseline_storage_)
    {
    }

    ~ESkinMatrix() noexcept override = default;

private:
    uint16_t raw_storage_[2][kElementCount]{};
    uint16_t filtered_storage_[2][kElementCount]{};
    float    lpf_storage_[kElementCount]{};
    uint16_t baseline_storage_[kElementCount]{};
};

} // namespace sdk::tactile
