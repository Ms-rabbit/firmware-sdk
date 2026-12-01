# =============================================================================
# Layer 2: Components 产品线共享组件
# 架构铁律：仅允许单向依赖 plat::* 与其他 sdk::*，严禁出现芯片寄存器或 RTOS 头文件。
# =============================================================================

# 1. sdk::ota_protocol (纯 C11 OTA CAN 协议编解码，Bootloader + App 共用)
add_library(sdk_ota_protocol STATIC
    src/ota/ota_protocol.c
)
add_library(sdk::ota_protocol ALIAS sdk_ota_protocol)
target_include_directories(sdk_ota_protocol
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(sdk_ota_protocol
    PUBLIC
        plat::base
    PRIVATE
        sdk_internal_warnings
)

# 2. sdk::boot_record (纯 C11 OTA 试运行状态机与双副本持久化，Bootloader + App 共用)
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

# 聚合 Target：sdk::ota（Bootloader/App 也可仅按需链接上述单一子库）
add_library(sdk_ota INTERFACE)
add_library(sdk::ota ALIAS sdk_ota)
target_link_libraries(sdk_ota
    INTERFACE
        sdk::ota_protocol
        sdk::boot_record
)

# 3. sdk::finger_protocol (纯 C11 灵巧手 CAN-FD V2.0 业务协议栈，App / 上位机共用)
add_library(sdk_finger_protocol STATIC
    src/protocol/finger_protocol.c
    src/protocol/finger_protocol_payload.c
    src/protocol/finger_protocol_validate.c
)
add_library(sdk::finger_protocol ALIAS sdk_finger_protocol)
target_include_directories(sdk_finger_protocol
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(sdk_finger_protocol
    PUBLIC
        plat::base
    PRIVATE
        sdk_internal_warnings
)

# 4. sdk::encoder (C++17 位置编码器抽象 + MPS MA600 多实例驱动)
add_library(sdk_encoder STATIC
    src/encoder/ma600.cpp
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

# 6. sdk::motor (C++17 通用电机抽象 + 通用 TxScheduler + 纯 Gaia 驱动)
add_library(sdk_motor STATIC
    src/motor/gaia_protocol.cpp
    src/motor/gaia_device.cpp
    src/motor/gaia_link.cpp
    src/motor/gaia_handshake.cpp
    src/motor/gaia_motor_driver.cpp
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

# 7. sdk::motion (C++17 关节运动学融合 + 外环控制器 + 单轴执行器编排)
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
