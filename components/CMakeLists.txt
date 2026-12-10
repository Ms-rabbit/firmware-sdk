# =============================================================================
# Layer 2: Components 产品线共享组件
# 架构铁律：仅允许单向依赖 plat::* 与其他 sdk::*，严禁出现芯片寄存器、RTOS 或上位机业务协议。
# =============================================================================

# 1. sdk::boot_record (纯 C11 固件试运行状态机与双副本持久化，Bootloader + App 共用)
add_library(sdk_boot_record STATIC
    src/ota/boot_record.c
)
add_library(sdk::boot_record ALIAS sdk_boot_record)
target_include_directories(sdk_boot_record
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(sdk_boot_record
    PUBLIC
        plat::storage
        plat::base
    PRIVATE
        sdk_internal_warnings
)

# 2. sdk::encoder (C++17 位置编码器抽象 + MPS MA600 / KTH7823 多实例驱动)
add_library(sdk_encoder STATIC
    src/encoder/ma600.cpp
    src/encoder/kth7823.cpp
)
add_library(sdk::encoder ALIAS sdk_encoder)
target_include_directories(sdk_encoder
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(sdk_encoder
    PUBLIC
        plat::base
    PRIVATE
        sdk_internal_warnings
)

# 5. sdk::strain (C++17 多通道电桥应变片驱动，内置 1D 标量卡尔曼)
add_library(sdk_strain STATIC
    src/strain/strain_bridge.cpp
)
add_library(sdk::strain ALIAS sdk_strain)
target_include_directories(sdk_strain
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(sdk_strain
    PRIVATE
        sdk_internal_warnings
)

# 6. sdk::motor (C++17 通用电机抽象 + 通用 TxScheduler + Gaia / TMC6460 / PWM 驱动)
add_library(sdk_motor STATIC
    src/motor/gaia_protocol.cpp
    src/motor/gaia_device.cpp
    src/motor/gaia_link.cpp
    src/motor/gaia_handshake.cpp
    src/motor/gaia_motor_driver.cpp
    src/motor/tmc6460_motor_driver.cpp
    src/motor/pwm_motor_driver.cpp
)
add_library(sdk::motor ALIAS sdk_motor)
target_include_directories(sdk_motor
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(sdk_motor
    PUBLIC
        plat::uart_bus
        plat::sync
        plat::base
    PRIVATE
        sdk_internal_warnings
)

# 7a. sdk::motion_algo (独立纯 C11 通用控制算法：PID / 五次 S 曲线 / 二阶导纳，零 C++/电机/编码器依赖)
add_library(sdk_motion_algo STATIC
    src/motion/pid_controller.c
    src/motion/quintic_scurve.c
    src/motion/admittance_controller.c
)
add_library(sdk::motion_algo ALIAS sdk_motion_algo)
target_include_directories(sdk_motion_algo
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(sdk_motion_algo
    PUBLIC
        plat::base
    PRIVATE
        sdk_internal_warnings
)

# 7b. sdk::motion (关节运动学融合 + 外环控制器)
add_library(sdk_motion STATIC
    src/motion/joint.cpp
    src/motion/joint_controller.cpp
    src/motion/joint_actuator.cpp
)
add_library(sdk::motion ALIAS sdk_motion)
target_include_directories(sdk_motion
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(sdk_motion
    PUBLIC
        sdk::motion_algo
        sdk::motor
        sdk::encoder
        plat::base
    PRIVATE
        sdk_internal_warnings
)

# 8. sdk::tactile (C++17 多维度电子皮肤压力矩阵驱动，含纯 C11 硬件契约与双缓冲零撕裂快照)
add_library(sdk_tactile STATIC
    src/tactile/eskin_matrix.cpp
)
add_library(sdk::tactile ALIAS sdk_tactile)
target_include_directories(sdk_tactile
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(sdk_tactile
    PUBLIC
        plat::sync
    PRIVATE
        sdk_internal_warnings
)

# 9. sdk::temperature (C++17 NTC 温度传感器驱动，内置 1D 卡尔曼滤波与三级热保护)
add_library(sdk_temperature STATIC
    src/temperature/ntc_sensor.cpp
)
add_library(sdk::temperature ALIAS sdk_temperature)
target_include_directories(sdk_temperature
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(sdk_temperature
    PRIVATE
        sdk_internal_warnings
)

# 10. sdk::periph (C++17 通用板级辅助外设：PWM 散热风扇 + RGB 状态灯)
add_library(sdk_periph STATIC
    src/periph/pwm_fan.cpp
    src/periph/rgb_led.cpp
)
add_library(sdk::periph ALIAS sdk_periph)
target_include_directories(sdk_periph
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(sdk_periph
    PRIVATE
        sdk_internal_warnings
)
