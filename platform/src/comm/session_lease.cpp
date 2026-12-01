/*!
    \file       session_lease.cpp
    \brief      协议无关的连接租约与配置窗口状态机实现 (C++17)
*/
#include "plat/comm/session_lease.hpp"

namespace plat::comm {

void SessionLease::reset() noexcept
{
    bound_id_    = 0U;
    generation_  = 0U;
    configured_  = false;
    maintenance_ = false;
}

bool SessionLease::bind(uint32_t session_id) noexcept
{
    if (session_id == 0U)
    {
        return false;
    }

    const bool changed = (session_id != bound_id_) || configured_ || maintenance_;
    bound_id_          = session_id;
    configured_        = false;
    maintenance_       = false;
    if (changed)
    {
        generation_++;
    }
    return changed;
}

void SessionLease::close() noexcept
{
    bound_id_    = 0U;
    configured_  = false;
    maintenance_ = false;
    generation_++;
}

void SessionLease::deactivate() noexcept
{
    configured_  = false;
    maintenance_ = false;
    generation_++;
}

void SessionLease::markConfigured() noexcept
{
    configured_ = true;
    generation_++;
}

void SessionLease::enterMaintenance() noexcept
{
    maintenance_ = true;
    generation_++;
}

void SessionLease::leaveMaintenance() noexcept
{
    maintenance_ = false;
    generation_++;
}

} // namespace plat::comm
