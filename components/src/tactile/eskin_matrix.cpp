/*!
    \file       eskin_matrix.cpp
    \brief      多维度电子皮肤（行列扫描压力矩阵）核心驱动实现
*/

#include "sdk/tactile/eskin_matrix.hpp"
#include "plat/sync/critical_guard.hpp"
#include <climits>
#include <cmath>
#include <cstring>

namespace sdk::tactile {

namespace {

uint32_t floatToBits(float v) noexcept
{
    uint32_t bits = 0U;
    std::memcpy(&bits, &v, sizeof(bits));
    return bits;
}

float bitsToFloat(uint32_t bits) noexcept
{
    float v = 0.0f;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}

uint16_t roundClampU16(float v) noexcept
{
    if (v <= 0.0f)
    {
        return 0U;
    }
    if (v >= 65535.0f)
    {
        return 65535U;
    }
    return static_cast<uint16_t>(v + 0.5f);
}

int16_t saturateI32ToI16(int32_t v) noexcept
{
    if (v > static_cast<int32_t>(INT16_MAX))
    {
        return INT16_MAX;
    }
    if (v < static_cast<int32_t>(INT16_MIN))
    {
        return INT16_MIN;
    }
    return static_cast<int16_t>(v);
}

} // namespace

ESkinMatrixBase::ESkinMatrixBase(const ESkinHwOps_t& hw_ops,
                                 void*               hw_ctx,
                                 uint8_t             rows,
                                 uint8_t             cols,
                                 uint16_t*           raw_buf0,
                                 uint16_t*           raw_buf1,
                                 uint16_t*           filtered_buf0,
                                 uint16_t*           filtered_buf1,
                                 float*              lpf_state,
                                 uint16_t*           baseline) noexcept
    : hw_(hw_ops),
      ctx_(hw_ctx),
      rows_(rows),
      cols_(cols),
      count_(static_cast<uint16_t>(static_cast<uint16_t>(rows) * static_cast<uint16_t>(cols))),
      raw_buf_{raw_buf0, raw_buf1},
      filtered_buf_{filtered_buf0, filtered_buf1},
      lpf_state_(lpf_state),
      baseline_(baseline),
      lpf_alpha_bits_(floatToBits(kDefaultLpfAlpha))
{
}

bool ESkinMatrixBase::init() noexcept
{
    if (!ESkinHw_IsValid(&hw_) || (rows_ == 0U) || (cols_ == 0U) || (raw_buf_[0] == nullptr) ||
        (raw_buf_[1] == nullptr) || (filtered_buf_[0] == nullptr) || (filtered_buf_[1] == nullptr) ||
        (lpf_state_ == nullptr) || (baseline_ == nullptr))
    {
        initialized_ = false;
        return false;
    }

    reset();

    if ((hw_.init != nullptr) && !hw_.init(ctx_))
    {
        initialized_ = false;
        return false;
    }

    /* 预选通起始节点 (0, 0)，等待硬件定时触发首点转换 */
    hw_.select_row(ctx_, 0U);
    hw_.select_col(ctx_, 0U);
    initialized_ = true;
    return true;
}

void ESkinMatrixBase::reset() noexcept
{
    plat::sync::CriticalGuard guard;

    initialized_      = false;
    first_frame_done_ = false;
    tared_            = false;
    cur_row_          = 0U;
    cur_col_          = 0U;
    frame_ts_ms_[0]   = 0U;
    frame_ts_ms_[1]   = 0U;
    front_idx_.store(0U, std::memory_order_relaxed);
    frame_seq_.store(0U, std::memory_order_relaxed);

    const std::size_t bytes_u16 = static_cast<std::size_t>(count_) * sizeof(uint16_t);
    const std::size_t bytes_f32 = static_cast<std::size_t>(count_) * sizeof(float);
    if (count_ > 0U)
    {
        std::memset(raw_buf_[0], 0, bytes_u16);
        std::memset(raw_buf_[1], 0, bytes_u16);
        std::memset(filtered_buf_[0], 0, bytes_u16);
        std::memset(filtered_buf_[1], 0, bytes_u16);
        std::memset(lpf_state_, 0, bytes_f32);
        std::memset(baseline_, 0, bytes_u16);
    }

    if (hw_.release_all != nullptr)
    {
        hw_.release_all(ctx_);
    }
}

void ESkinMatrixBase::onSampleISR(uint16_t raw_adc, uint32_t now_ms) noexcept
{
    if (!initialized_)
    {
        return;
    }

    const uint8_t  back = static_cast<uint8_t>(front_idx_.load(std::memory_order_relaxed) ^ 1U);
    const uint16_t flat = static_cast<uint16_t>(static_cast<uint16_t>(cur_row_) * cols_ + cur_col_);

    /* 1. 记录原始采样值 */
    raw_buf_[back][flat] = raw_adc;

    /* 2. 浮点一阶 IIR 低通滤波：首帧直通初始化免拖尾，输出四舍五入无稳态死区 */
    float y = static_cast<float>(raw_adc);
    if (first_frame_done_)
    {
        const float alpha = bitsToFloat(lpf_alpha_bits_.load(std::memory_order_relaxed));
        const float prev  = lpf_state_[flat];
        y                 = prev + alpha * (y - prev);
    }
    lpf_state_[flat]          = y;
    filtered_buf_[back][flat] = roundClampU16(y);

    /* 3. 推进扫描游标 (行优先) */
    bool frame_done  = false;
    bool row_changed = false;

    ++cur_col_;
    if (cur_col_ >= cols_)
    {
        cur_col_    = 0U;
        row_changed = true;
        ++cur_row_;
        if (cur_row_ >= rows_)
        {
            cur_row_          = 0U;
            first_frame_done_ = true;
            frame_done        = true;
        }
    }

    /* 4. 整帧完成时原子发布前台快照 */
    if (frame_done)
    {
        frame_ts_ms_[back] = now_ms;
        front_idx_.store(back, std::memory_order_release);
        frame_seq_.fetch_add(1U, std::memory_order_release);
    }

    /* 5. 提前切通下一个物理节点，最大化模拟信号建立时间 */
    if (row_changed)
    {
        hw_.select_row(ctx_, cur_row_);
    }
    hw_.select_col(ctx_, cur_col_);

    /* 6. 触发可选实例回调（如唤醒处理任务） */
    if (frame_done && (frame_cb_ != nullptr))
    {
        frame_cb_(frame_cb_ctx_);
    }
}

bool ESkinMatrixBase::readBufferConsistent(uint16_t* const (&bufs)[2],
                                           uint16_t*         out_data,
                                           std::size_t       max_len,
                                           TactileFrameMeta* out_meta) const noexcept
{
    if ((out_data == nullptr) || (max_len < static_cast<std::size_t>(count_)) || (count_ == 0U))
    {
        return false;
    }

    const std::size_t bytes = static_cast<std::size_t>(count_) * sizeof(uint16_t);

    /* 无锁快路径：拷贝前后校验 frame_seq 未变更即保证整帧零撕裂 */
    for (uint8_t attempt = 0U; attempt < kMaxReadRetries; ++attempt)
    {
        const uint32_t seq1 = frame_seq_.load(std::memory_order_acquire);
        if (seq1 == 0U)
        {
            return false;
        }
        const uint8_t  idx = front_idx_.load(std::memory_order_acquire);
        const uint32_t ts  = frame_ts_ms_[idx];
        std::memcpy(out_data, bufs[idx], bytes);
        std::atomic_thread_fence(std::memory_order_acquire);
        const uint32_t seq2 = frame_seq_.load(std::memory_order_relaxed);
        if (seq1 == seq2)
        {
            if (out_meta != nullptr)
            {
                out_meta->frame_seq    = seq1;
                out_meta->timestamp_ms = ts;
                out_meta->rows         = rows_;
                out_meta->cols         = cols_;
                out_meta->tared        = tared_;
            }
            return true;
        }
    }

    /* 极端高频抢占兜底：短临界区保证确定性有界完成 */
    plat::sync::CriticalGuard guard;
    const uint32_t            seq = frame_seq_.load(std::memory_order_relaxed);
    if (seq == 0U)
    {
        return false;
    }
    const uint8_t idx = front_idx_.load(std::memory_order_relaxed);
    std::memcpy(out_data, bufs[idx], bytes);
    if (out_meta != nullptr)
    {
        out_meta->frame_seq    = seq;
        out_meta->timestamp_ms = frame_ts_ms_[idx];
        out_meta->rows         = rows_;
        out_meta->cols         = cols_;
        out_meta->tared        = tared_;
    }
    return true;
}

bool ESkinMatrixBase::readFrame(uint16_t*         out_filtered,
                                std::size_t       max_len,
                                TactileFrameMeta* out_meta) const noexcept
{
    return readBufferConsistent(filtered_buf_, out_filtered, max_len, out_meta);
}

bool ESkinMatrixBase::readRawFrame(uint16_t*         out_raw,
                                   std::size_t       max_len,
                                   TactileFrameMeta* out_meta) const noexcept
{
    return readBufferConsistent(raw_buf_, out_raw, max_len, out_meta);
}

bool ESkinMatrixBase::readNetFrame(int16_t*          out_net,
                                   std::size_t       max_len,
                                   TactileFrameMeta* out_meta) const noexcept
{
    if ((out_net == nullptr) || (max_len < static_cast<std::size_t>(count_)) || (count_ == 0U))
    {
        return false;
    }

    /* 无锁快路径：读取同一完整帧并扣除基线 */
    for (uint8_t attempt = 0U; attempt < kMaxReadRetries; ++attempt)
    {
        const uint32_t seq1 = frame_seq_.load(std::memory_order_acquire);
        if (seq1 == 0U)
        {
            return false;
        }
        const uint8_t  idx   = front_idx_.load(std::memory_order_acquire);
        const uint32_t ts    = frame_ts_ms_[idx];
        const bool     tared = tared_;
        for (uint16_t i = 0U; i < count_; ++i)
        {
            const int32_t diff = static_cast<int32_t>(filtered_buf_[idx][i]) -
                                 (tared ? static_cast<int32_t>(baseline_[i]) : 0);
            out_net[i] = saturateI32ToI16(diff);
        }
        std::atomic_thread_fence(std::memory_order_acquire);
        const uint32_t seq2 = frame_seq_.load(std::memory_order_relaxed);
        if (seq1 == seq2)
        {
            if (out_meta != nullptr)
            {
                out_meta->frame_seq    = seq1;
                out_meta->timestamp_ms = ts;
                out_meta->rows         = rows_;
                out_meta->cols         = cols_;
                out_meta->tared        = tared;
            }
            return true;
        }
    }

    plat::sync::CriticalGuard guard;
    const uint32_t            seq = frame_seq_.load(std::memory_order_relaxed);
    if (seq == 0U)
    {
        return false;
    }
    const uint8_t idx   = front_idx_.load(std::memory_order_relaxed);
    const bool    tared = tared_;
    for (uint16_t i = 0U; i < count_; ++i)
    {
        const int32_t diff = static_cast<int32_t>(filtered_buf_[idx][i]) -
                             (tared ? static_cast<int32_t>(baseline_[i]) : 0);
        out_net[i] = saturateI32ToI16(diff);
    }
    if (out_meta != nullptr)
    {
        out_meta->frame_seq    = seq;
        out_meta->timestamp_ms = frame_ts_ms_[idx];
        out_meta->rows         = rows_;
        out_meta->cols         = cols_;
        out_meta->tared        = tared;
    }
    return true;
}

uint16_t ESkinMatrixBase::filteredAt(uint8_t row, uint8_t col) const noexcept
{
    if ((row >= rows_) || (col >= cols_) || (frame_seq_.load(std::memory_order_acquire) == 0U))
    {
        return 0U;
    }
    const uint8_t  idx  = front_idx_.load(std::memory_order_acquire);
    const uint16_t flat = static_cast<uint16_t>(static_cast<uint16_t>(row) * cols_ + col);
    return filtered_buf_[idx][flat];
}

uint16_t ESkinMatrixBase::rawAt(uint8_t row, uint8_t col) const noexcept
{
    if ((row >= rows_) || (col >= cols_) || (frame_seq_.load(std::memory_order_acquire) == 0U))
    {
        return 0U;
    }
    const uint8_t  idx  = front_idx_.load(std::memory_order_acquire);
    const uint16_t flat = static_cast<uint16_t>(static_cast<uint16_t>(row) * cols_ + col);
    return raw_buf_[idx][flat];
}

int16_t ESkinMatrixBase::netAt(uint8_t row, uint8_t col) const noexcept
{
    if ((row >= rows_) || (col >= cols_) || (frame_seq_.load(std::memory_order_acquire) == 0U))
    {
        return 0;
    }
    const uint8_t  idx  = front_idx_.load(std::memory_order_acquire);
    const uint16_t flat = static_cast<uint16_t>(static_cast<uint16_t>(row) * cols_ + col);
    const int32_t  diff = static_cast<int32_t>(filtered_buf_[idx][flat]) -
                          (tared_ ? static_cast<int32_t>(baseline_[flat]) : 0);
    return saturateI32ToI16(diff);
}

bool ESkinMatrixBase::setLpfAlpha(float alpha) noexcept
{
    if (!std::isfinite(alpha) || (alpha < 0.0f) || (alpha > 1.0f))
    {
        return false;
    }
    lpf_alpha_bits_.store(floatToBits(alpha), std::memory_order_relaxed);
    return true;
}

float ESkinMatrixBase::lpfAlpha() const noexcept
{
    return bitsToFloat(lpf_alpha_bits_.load(std::memory_order_relaxed));
}

bool ESkinMatrixBase::tare() noexcept
{
    if (!readFrame(baseline_, count_, nullptr))
    {
        return false;
    }
    tared_ = true;
    return true;
}

void ESkinMatrixBase::clearTare() noexcept
{
    plat::sync::CriticalGuard guard;
    tared_ = false;
    if (count_ > 0U)
    {
        std::memset(baseline_, 0, static_cast<std::size_t>(count_) * sizeof(uint16_t));
    }
}

void ESkinMatrixBase::setFrameReadyCallback(FrameReadyCallback cb, void* cb_ctx) noexcept
{
    plat::sync::CriticalGuard guard;
    frame_cb_     = cb;
    frame_cb_ctx_ = cb_ctx;
}

} // namespace sdk::tactile
