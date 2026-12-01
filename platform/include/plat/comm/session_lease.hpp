/*!
    \file       session_lease.hpp
    \brief      协议无关的连接租约与配置窗口状态机 (C++17)
    \details    仅管理通信连接本身（绑定 ID、配置就绪、维护配置窗口、变更代次）；
                零具体业务协议依赖、零硬件状态耦合。
*/
#pragma once

#include <cstdint>

namespace plat::comm {

class SessionLease final {
public:
    /*! \brief 完全复位连接状态（上电初始化使用，generation 归零） */
    void reset() noexcept;

    /*! \brief 绑定或重绑会话令牌，并重置配置与维护窗口；状态有变更时返回 true 并递增 generation */
    bool bind(uint32_t session_id) noexcept;

    /*! \brief 关闭并解绑当前会话（递增 generation，通知各通道重置） */
    void close() noexcept;

    /*! \brief 保留当前绑定 ID，但关闭数据流与维护窗口（递增 generation） */
    void deactivate() noexcept;

    /*! \brief 标记当前会话已完成通信配置（递增 generation） */
    void markConfigured() noexcept;

    /*! \brief 开启或关闭维护配置窗口（递增 generation） */
    void enterMaintenance() noexcept;
    void leaveMaintenance() noexcept;

    uint32_t boundId() const noexcept      { return bound_id_; }
    uint32_t generation() const noexcept   { return generation_; }
    bool     isBound() const noexcept      { return bound_id_ != 0U; }
    bool     isConfigured() const noexcept { return configured_; }
    bool     inMaintenance() const noexcept { return maintenance_; }

    bool isBoundTo(uint32_t session_id) const noexcept
    {
        return (bound_id_ != 0U) && (bound_id_ == session_id);
    }

    /*! \brief 当前连接是否具备开启周期数据流的条件 */
    bool canStream() const noexcept
    {
        return isBound() && configured_ && !maintenance_;
    }

    /*! \brief 当前连接是否允许受理指定 session_id 的实时控制/数据帧 */
    bool isActiveFor(uint32_t session_id) const noexcept
    {
        return configured_ && !maintenance_ && isBoundTo(session_id);
    }

private:
    uint32_t bound_id_{0U};
    uint32_t generation_{0U};
    bool     configured_{false};
    bool     maintenance_{false};
};

} // namespace plat::comm
