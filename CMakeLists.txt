cmake_minimum_required(VERSION 3.20)

project(firmware_sdk
    VERSION 0.1.0
    LANGUAGES C CXX
)

option(SDK_BUILD_TESTS "Build PC host unit tests using GoogleTest" ON)
option(SDK_BUILD_EXAMPLES "Build PC host end-to-end integration examples" ON)
option(SDK_STRICT_WARNINGS "Enable -Wall -Wextra -Werror on SDK targets" ON)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_C_USE_RESPONSE_FILE_FOR_INCLUDES OFF)
set(CMAKE_CXX_USE_RESPONSE_FILE_FOR_INCLUDES OFF)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 统一供 SDK 内部库 Target 使用的严格编译选项（与 STD-COD-EMB-001 及 MCU 嵌入式红线一致）
add_library(sdk_internal_warnings INTERFACE)
if(SDK_STRICT_WARNINGS)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(sdk_internal_warnings INTERFACE
            -Wall
            -Wextra
            -Werror
            -Wshadow
            -Wundef
            -Wvla
            $<$<COMPILE_LANGUAGE:C>:-Wstrict-prototypes>
            $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>
            $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>
        )
    endif()
endif()

# Layer 1: 跨项目通用平台底座（物理隔离，禁止依赖 components/）
add_subdirectory(platform)

# Layer 2: 产品线共享组件（单向依赖 platform/）
add_subdirectory(components)

# PC 宿主机单元测试套件与端到端集成示例（交叉编译时自动屏蔽）
if(NOT CMAKE_CROSSCOMPILING)
    if(SDK_BUILD_TESTS OR SDK_BUILD_EXAMPLES)
        include(CTest)
        enable_testing()
    endif()
    if(SDK_BUILD_TESTS)
        add_subdirectory(tests)
    endif()
    if(SDK_BUILD_EXAMPLES)
        add_subdirectory(examples)
    endif()
endif()
