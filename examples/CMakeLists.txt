# =============================================================================
# Firmware SDK 端到端集成示例（同时作为 CTest 跨模块接口咬合回归测试）
# =============================================================================

add_executable(example_dual_axis_finger_board
    dual_axis_finger_board/main.cpp
)

target_link_libraries(example_dual_axis_finger_board
    PRIVATE
        plat::base
        plat::sync
        plat::container
        plat::bus
        plat::comm
        sdk::finger_protocol
        sdk::encoder
        sdk::strain
        sdk::motor
        sdk::motion
        sdk_internal_warnings
)

add_test(
    NAME example.dual_axis_finger_board
    COMMAND example_dual_axis_finger_board
)
