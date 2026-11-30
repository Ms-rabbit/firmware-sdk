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
