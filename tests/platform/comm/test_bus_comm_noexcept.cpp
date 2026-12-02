/*!
    \file       test_bus_comm_noexcept.cpp
    \brief      C++17 (-fno-exceptions -fno-rtti -Wall -Wextra -Werror) 头文件与库编译门禁校验
*/
#include "plat/bus/can_bus.h"
#include "plat/bus/uart_bus.h"
#include "plat/comm/can_fd_transport.hpp"
#include "plat/comm/comm_hub.hpp"
#include "plat/comm/session_lease.hpp"
#include "plat/comm/telemetry_schedulers.hpp"
#include <cstdio>

int main()
{
    plat::comm::SessionLease lease{};
    lease.reset();
    if (!lease.bind(1U))
    {
        return 1;
    }
    lease.markConfigured();
    if (!lease.isActiveFor(1U))
    {
        return 2;
    }
    if (plat::comm::CanFdTransport::lenToDlc(64U) != 15U)
    {
        return 3;
    }

    plat::comm::PhasedGrid<4U>     grid{};
    plat::comm::FaultEdgeTracker   fault_edge{};
    plat::comm::HeartbeatScheduler hb{};
    grid.reset();
    fault_edge.reset();
    hb.reset();

    uint8_t  ch  = 0U;
    uint16_t seq = 0U;
    if (!grid.nextUniform(1U, 1U, 1000U, 0U, 100U, 4U, ch, seq) || (ch != 0U) || (seq != 0U))
    {
        return 4;
    }
    if (!hb.isDue(0U, seq) || (seq != 0U))
    {
        return 5;
    }
    hb.commit(0U, 100U);
    if (!fault_edge.shouldEmit(10U, 1U, 5U, true, seq) || (seq != 0U))
    {
        return 6;
    }
    fault_edge.commit(10U, 50U, 1U, 5U);

    std::puts("PASS: test_bus_comm_noexcept");
    return 0;
}
