# =============================================================================
# ARM Cortex-M33 (GD32 / STM32 等硬浮点 FPv5-SP-D16) 交叉编译 Toolchain 文件
# =============================================================================
# 使用方式：
#   1. 若 arm-none-eabi-gcc 已在 PATH 中：
#        cmake --preset arm-cortex-m33
#        cmake --build --preset arm-cortex-m33
#   2. 若工具链在自定义目录，可通过环境变量 ARM_TOOLCHAIN_BIN 或 -DARM_TOOLCHAIN_BIN=... 指定：
#        $env:ARM_TOOLCHAIN_BIN = "D:\path\to\arm-gnu-toolchain\bin"
#        cmake --preset arm-cortex-m33
# =============================================================================

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

# 裸机交叉编译无需链接启动文件/链接脚本即可通过 CMake 编译器探测
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# 查找工具链目录：命令行缓存 > 环境变量 > 系统 PATH
set(_arm_search_hints "")
if(DEFINED ARM_TOOLCHAIN_BIN AND NOT "${ARM_TOOLCHAIN_BIN}" STREQUAL "")
    list(APPEND _arm_search_hints "${ARM_TOOLCHAIN_BIN}")
elseif(DEFINED ENV{ARM_TOOLCHAIN_BIN} AND NOT "$ENV{ARM_TOOLCHAIN_BIN}" STREQUAL "")
    list(APPEND _arm_search_hints "$ENV{ARM_TOOLCHAIN_BIN}")
endif()

find_program(ARM_GCC_EXECUTABLE
    NAMES arm-none-eabi-gcc arm-none-eabi-gcc.exe
    HINTS ${_arm_search_hints}
)
find_program(ARM_GXX_EXECUTABLE
    NAMES arm-none-eabi-g++ arm-none-eabi-g++.exe
    HINTS ${_arm_search_hints}
)
find_program(ARM_AR_EXECUTABLE
    NAMES arm-none-eabi-ar arm-none-eabi-ar.exe
    HINTS ${_arm_search_hints}
)
find_program(ARM_OBJCOPY_EXECUTABLE
    NAMES arm-none-eabi-objcopy arm-none-eabi-objcopy.exe
    HINTS ${_arm_search_hints}
)
find_program(ARM_SIZE_EXECUTABLE
    NAMES arm-none-eabi-size arm-none-eabi-size.exe
    HINTS ${_arm_search_hints}
)

if(NOT ARM_GCC_EXECUTABLE OR NOT ARM_GXX_EXECUTABLE)
    message(FATAL_ERROR
        "未找到 arm-none-eabi-gcc / arm-none-eabi-g++。\n"
        "请将 ARM GCC 工具链的 bin 目录加入 PATH，或设置环境变量 ARM_TOOLCHAIN_BIN / 传入 -DARM_TOOLCHAIN_BIN=<dir>。"
    )
endif()

set(CMAKE_C_COMPILER   "${ARM_GCC_EXECUTABLE}")
set(CMAKE_CXX_COMPILER "${ARM_GXX_EXECUTABLE}")
if(ARM_AR_EXECUTABLE)
    set(CMAKE_AR "${ARM_AR_EXECUTABLE}")
endif()
if(ARM_OBJCOPY_EXECUTABLE)
    set(CMAKE_OBJCOPY "${ARM_OBJCOPY_EXECUTABLE}")
endif()
if(ARM_SIZE_EXECUTABLE)
    set(CMAKE_SIZE "${ARM_SIZE_EXECUTABLE}")
endif()

# 与 GD32 Cortex-M33 板卡工程一致的 CPU / 硬件单精度浮点 ABI 标志
set(SDK_MCU_FLAGS "-mcpu=cortex-m33 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard -ffunction-sections -fdata-sections")

set(CMAKE_C_FLAGS_INIT   "${SDK_MCU_FLAGS}")
set(CMAKE_CXX_FLAGS_INIT "${SDK_MCU_FLAGS}")
set(CMAKE_ASM_FLAGS_INIT "${SDK_MCU_FLAGS}")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
