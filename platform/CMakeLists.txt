# =============================================================================
# Layer 1: Platform 跨项目通用平台底座
# 架构铁律：仅允许引用 platform/include，严禁依赖 components/、芯片头文件或 RTOS。
# =============================================================================

# 1. plat::base (无状态基础原语与纯算法)
add_library(plat_base STATIC
    src/base/crc32.c
    src/base/sha256.c
)
add_library(plat::base ALIAS plat_base)
target_include_directories(plat_base
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(plat_base
    PRIVATE
        sdk_internal_warnings
)

# 2. plat::sync (跨上下文同步与无锁快照原语, Header-Only)
add_library(plat_sync INTERFACE)
add_library(plat::sync ALIAS plat_sync)
target_include_directories(plat_sync
    INTERFACE
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

# 3. plat::container (纯静态零堆数据结构, Header-Only, 零同步依赖)
add_library(plat_container INTERFACE)
add_library(plat::container ALIAS plat_container)
target_include_directories(plat_container
    INTERFACE
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

# 4. plat::storage (纯 C11 非易失块存储与环形追加日志引擎)
add_library(plat_storage STATIC
    src/storage/storage_block.c
    src/storage/storage_journal.c
)
add_library(plat::storage ALIAS plat_storage)
target_include_directories(plat_storage
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(plat_storage
    PUBLIC
        plat::base
    PRIVATE
        sdk_internal_warnings
)

# 5. plat::bus (纯 C11 物理总线中间件：can_bus + 零 RTOS 依赖 uart_bus)
add_library(plat_uart_bus STATIC
    src/bus/uart_bus.c
)
add_library(plat::uart_bus ALIAS plat_uart_bus)
target_include_directories(plat_uart_bus
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(plat_uart_bus
    PRIVATE
        sdk_internal_warnings
)

add_library(plat_can_bus STATIC
    src/bus/can_bus.c
)
add_library(plat::can_bus ALIAS plat_can_bus)
target_include_directories(plat_can_bus
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(plat_can_bus
    PRIVATE
        sdk_internal_warnings
)

add_library(plat_usb_hid_bus STATIC
    src/bus/usb_hid_bus.c
)
add_library(plat::usb_hid_bus ALIAS plat_usb_hid_bus)
target_include_directories(plat_usb_hid_bus
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(plat_usb_hid_bus
    PUBLIC
        plat::base
    PRIVATE
        sdk_internal_warnings
)

add_library(plat_bus INTERFACE)
add_library(plat::bus ALIAS plat_bus)
target_link_libraries(plat_bus
    INTERFACE
        plat::can_bus
        plat::uart_bus
        plat::usb_hid_bus
)

# 6. plat::comm (协议无关表驱动通信核心：CommHub + CanFdTransport + SessionLease)
add_library(plat_comm STATIC
    src/comm/comm_hub.cpp
    src/comm/can_fd_transport.cpp
    src/comm/session_lease.cpp
)
add_library(plat::comm ALIAS plat_comm)
target_include_directories(plat_comm
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(plat_comm
    PUBLIC
        plat::can_bus
        plat::base
    PRIVATE
        sdk_internal_warnings
)
