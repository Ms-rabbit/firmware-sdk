/*!
    \file       encoder.hpp
    \brief      位置编码器通用抽象接口（物理量输出，设备与板级无关）
*/
#pragma once

#include <cstdint>

namespace sdk::encoder {

/*! \brief 编码器单次物理量读数 */
struct EncoderReading {
    int32_t  position_urad{0};   /*!< 绝对角度 (urad)；单圈 [0, 2π)，多圈为累加值 */
    int32_t  velocity_urad_s{0}; /*!< 角速度 (urad/s)；0 表示不可用 */
    uint32_t timestamp_ms{0U};   /*!< 采样时标 (ms) */
    bool     valid{false};       /*!< 本次读数是否新鲜有效 */
};

class IEncoder {
public:
    virtual ~IEncoder() = default;

    /*! \brief 初始化底层外设与驱动状态 */
    virtual bool init() noexcept = 0;

    /*! \brief 周期服务入口：推进自检/异步采样并锁存最新读数 */
    virtual void poll(uint32_t now_ms) noexcept = 0;

    /*! \brief 读取最近一次有效读数（无效返回 false） */
    virtual bool read(EncoderReading& out) const noexcept = 0;

    /*! \brief 编码器是否在线/健康 */
    virtual bool isOnline() const noexcept = 0;
};

} // namespace sdk::encoder
