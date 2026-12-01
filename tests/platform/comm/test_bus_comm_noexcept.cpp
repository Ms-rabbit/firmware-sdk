/*!
    \file       test_bus_comm_noexcept.cpp
    \brief      C++17 (-fno-exceptions -fno-rtti -Wall -Wextra -Werror) 头文件与库编译门禁校验
*/
#include "plat/bus/can_bus.h"
#include "plat/bus/uart_bus.h"
#include "plat/comm/can_fd_transport.hpp"
#include "plat/comm/comm_hub.hpp"
#include "plat/comm/session_lease.hpp"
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
    std::puts("PASS: test_bus_comm_noexcept");
    return 0;
}
