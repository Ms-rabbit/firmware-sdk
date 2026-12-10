# =============================================================================
# Firmware SDK Host Unit Tests (GoogleTest + C11/NoExcept Guards)
# =============================================================================

set(GTEST_LOCAL_DIR "${PROJECT_SOURCE_DIR}/third_party/googletest")
if(EXISTS "${GTEST_LOCAL_DIR}/CMakeLists.txt")
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    set(BUILD_GMOCK ON CACHE BOOL "" FORCE)
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    add_subdirectory("${GTEST_LOCAL_DIR}" "${CMAKE_BINARY_DIR}/_deps/googletest" EXCLUDE_FROM_ALL)
else()
    find_package(GTest REQUIRED)
endif()

include(GoogleTest)

# -----------------------------------------------------------------------------
# 1. plat::base 门禁与单测
# -----------------------------------------------------------------------------
add_executable(test_base_c
    platform/base/test_base_c.c
)
target_link_libraries(test_base_c PRIVATE plat::base)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_base_c PRIVATE -Wall -Wextra -Werror -pedantic-errors)
endif()
add_test(NAME plat.base.c11_compat COMMAND test_base_c)

add_executable(test_base_noexcept
    platform/base/test_base_noexcept.cpp
)
target_link_libraries(test_base_noexcept PRIVATE plat::base sdk_internal_warnings)
add_test(NAME plat.base.cxx17_noexcept COMMAND test_base_noexcept)

add_executable(test_base
    platform/base/test_base.cpp
)
target_link_libraries(test_base PRIVATE plat::base GTest::gtest_main)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_base PRIVATE -Wall -Wextra -Werror)
endif()
gtest_discover_tests(test_base TEST_PREFIX "plat.base.")

# -----------------------------------------------------------------------------
# 2. plat::sync 与 plat::container 门禁与单测
# -----------------------------------------------------------------------------
add_executable(test_sync_container_noexcept
    platform/sync/test_sync_container_noexcept.cpp
)
target_link_libraries(test_sync_container_noexcept PRIVATE plat::sync plat::container sdk_internal_warnings)
add_test(NAME plat.sync_container.cxx17_noexcept COMMAND test_sync_container_noexcept)

add_executable(test_sync
    platform/sync/test_sync.cpp
)
target_link_libraries(test_sync PRIVATE plat::sync GTest::gtest_main)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_sync PRIVATE -Wall -Wextra -Werror)
endif()
gtest_discover_tests(test_sync TEST_PREFIX "plat.sync.")

add_executable(test_container
    platform/container/test_container.cpp
)
target_link_libraries(test_container PRIVATE plat::container GTest::gtest_main)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_container PRIVATE -Wall -Wextra -Werror)
endif()
gtest_discover_tests(test_container TEST_PREFIX "plat.container.")

# -----------------------------------------------------------------------------
# 3. plat::storage 门禁与单测
# -----------------------------------------------------------------------------
add_executable(test_storage_c
    platform/storage/test_storage_c.c
)
target_link_libraries(test_storage_c PRIVATE plat::storage)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_storage_c PRIVATE -Wall -Wextra -Werror -pedantic-errors)
endif()
add_test(NAME plat.storage.c11_compat COMMAND test_storage_c)

add_executable(test_storage
    platform/storage/test_storage.cpp
)
target_include_directories(test_storage PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/fakes")
target_link_libraries(test_storage PRIVATE plat::storage GTest::gtest_main)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_storage PRIVATE -Wall -Wextra -Werror)
endif()
gtest_discover_tests(test_storage TEST_PREFIX "plat.storage.")

# -----------------------------------------------------------------------------
# 4. plat::bus 与 plat::comm 门禁与单测
# -----------------------------------------------------------------------------
add_executable(test_bus_c
    platform/bus/test_bus_c.c
)
target_link_libraries(test_bus_c PRIVATE plat::bus)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_bus_c PRIVATE -Wall -Wextra -Werror -pedantic-errors)
endif()
add_test(NAME plat.bus.c11_compat COMMAND test_bus_c)

add_executable(test_bus_comm_noexcept
    platform/comm/test_bus_comm_noexcept.cpp
)
target_link_libraries(test_bus_comm_noexcept PRIVATE plat::bus plat::comm sdk_internal_warnings)
add_test(NAME plat.bus_comm.cxx17_noexcept COMMAND test_bus_comm_noexcept)

add_executable(test_bus
    platform/bus/test_bus.cpp
)
target_include_directories(test_bus PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/fakes")
target_link_libraries(test_bus PRIVATE plat::bus GTest::gtest_main)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_bus PRIVATE -Wall -Wextra -Werror)
endif()
gtest_discover_tests(test_bus TEST_PREFIX "plat.bus.")

add_executable(test_usb_hid_bus_c
    platform/bus/test_usb_hid_bus_c.c
)
target_link_libraries(test_usb_hid_bus_c PRIVATE plat::usb_hid_bus)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_usb_hid_bus_c PRIVATE -Wall -Wextra -Werror -pedantic-errors)
endif()
add_test(NAME plat.usb_hid_bus.c11_compat COMMAND test_usb_hid_bus_c)

add_executable(test_usb_hid_bus
    platform/bus/test_usb_hid_bus.cpp
)
target_link_libraries(test_usb_hid_bus PRIVATE plat::usb_hid_bus GTest::gtest_main)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_usb_hid_bus PRIVATE -Wall -Wextra -Werror)
endif()
gtest_discover_tests(test_usb_hid_bus TEST_PREFIX "plat.usb_hid_bus.")

add_executable(test_comm
    platform/comm/test_comm.cpp
)
target_include_directories(test_comm PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/fakes")
target_link_libraries(test_comm PRIVATE plat::comm GTest::gtest_main)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_comm PRIVATE -Wall -Wextra -Werror)
endif()
gtest_discover_tests(test_comm TEST_PREFIX "plat.comm.")

# -----------------------------------------------------------------------------
# 5. Layer 2: sdk::boot_record (固件试运行双副本持久化) 门禁与单测
# -----------------------------------------------------------------------------
add_executable(test_ota_c
    components/ota/test_ota_c.c
)
target_link_libraries(test_ota_c PRIVATE sdk::boot_record)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_ota_c PRIVATE -Wall -Wextra -Werror -pedantic-errors)
endif()
add_test(NAME sdk.boot_record.c11_compat COMMAND test_ota_c)

add_executable(test_ota
    components/ota/test_ota.cpp
)
target_include_directories(test_ota PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/fakes")
target_link_libraries(test_ota PRIVATE sdk::boot_record GTest::gtest_main)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_ota PRIVATE -Wall -Wextra -Werror)
endif()
gtest_discover_tests(test_ota TEST_PREFIX "sdk.boot_record.")

# -----------------------------------------------------------------------------
# 6. Layer 2: sdk::encoder & sdk::strain 门禁与单测
# -----------------------------------------------------------------------------
add_executable(test_sensor_hw_c
    components/sensors/test_sensor_hw_c.c
)
target_link_libraries(test_sensor_hw_c PRIVATE sdk::encoder sdk::strain)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_sensor_hw_c PRIVATE -Wall -Wextra -Werror -pedantic-errors)
endif()
add_test(NAME sdk.sensors.hw_c11_compat COMMAND test_sensor_hw_c)

add_executable(test_sensors_noexcept
    components/sensors/test_sensors_noexcept.cpp
)
target_link_libraries(test_sensors_noexcept PRIVATE sdk::encoder sdk::strain sdk_internal_warnings)
add_test(NAME sdk.sensors.cxx17_noexcept COMMAND test_sensors_noexcept)

add_executable(test_encoder
    components/sensors/test_encoder.cpp
)
target_include_directories(test_encoder PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/fakes")
target_link_libraries(test_encoder PRIVATE sdk::encoder GTest::gtest_main)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_encoder PRIVATE -Wall -Wextra -Werror)
endif()
gtest_discover_tests(test_encoder TEST_PREFIX "sdk.encoder.")

add_executable(test_strain
    components/sensors/test_strain.cpp
)
target_include_directories(test_strain PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/fakes")
target_link_libraries(test_strain PRIVATE sdk::strain GTest::gtest_main)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    # sdk::strain 以 -fno-rtti 编译，单测中实例化派生模板 StrainBridge<N> 需保持 RTTI 选项一致
    target_compile_options(test_strain PRIVATE -Wall -Wextra -Werror -fno-rtti)
endif()
gtest_discover_tests(test_strain TEST_PREFIX "sdk.strain.")

# -----------------------------------------------------------------------------
# 8. Layer 2: sdk::motor 门禁与端到端单测
# -----------------------------------------------------------------------------
add_executable(test_motor_noexcept
    components/motor/test_motor_noexcept.cpp
)
target_link_libraries(test_motor_noexcept PRIVATE sdk::motor sdk_internal_warnings)
add_test(NAME sdk.motor.cxx17_noexcept COMMAND test_motor_noexcept)

add_executable(test_motor
    components/motor/test_motor.cpp
)
target_include_directories(test_motor PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/fakes")
target_link_libraries(test_motor PRIVATE sdk::motor GTest::gtest_main)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_motor PRIVATE -Wall -Wextra -Werror)
endif()
gtest_discover_tests(test_motor TEST_PREFIX "sdk.motor.")

# -----------------------------------------------------------------------------
# 9. Layer 2: sdk::motion 门禁与单测
# -----------------------------------------------------------------------------
add_executable(test_motion_noexcept
    components/motion/test_motion_noexcept.cpp
)
target_link_libraries(test_motion_noexcept PRIVATE sdk::motion sdk_internal_warnings)
add_test(NAME sdk.motion.cxx17_noexcept COMMAND test_motion_noexcept)

add_executable(test_motion
    components/motion/test_motion.cpp
    components/motion/test_motion_algos.cpp
)
target_link_libraries(test_motion PRIVATE sdk::motion GTest::gtest_main)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_motion PRIVATE -Wall -Wextra -Werror)
endif()
gtest_discover_tests(test_motion TEST_PREFIX "sdk.motion.")

add_executable(test_motion_algos_c
    components/motion/test_motion_algos_c.c
)
target_link_libraries(test_motion_algos_c PRIVATE sdk::motion_algo)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_motion_algos_c PRIVATE -Wall -Wextra -Werror -pedantic-errors)
endif()
add_test(NAME sdk.motion.algos_c11_compat COMMAND test_motion_algos_c)

# -----------------------------------------------------------------------------
# 10. Layer 2: sdk::tactile 门禁与单测
# -----------------------------------------------------------------------------
add_executable(test_eskin_hw_c
    components/tactile/test_eskin_hw_c.c
)
target_link_libraries(test_eskin_hw_c PRIVATE sdk::tactile)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_eskin_hw_c PRIVATE -Wall -Wextra -Werror -pedantic-errors)
endif()
add_test(NAME sdk.tactile.hw_c11_compat COMMAND test_eskin_hw_c)

add_executable(test_tactile_noexcept
    components/tactile/test_tactile_noexcept.cpp
)
target_link_libraries(test_tactile_noexcept PRIVATE sdk::tactile sdk_internal_warnings)
add_test(NAME sdk.tactile.cxx17_noexcept COMMAND test_tactile_noexcept)

add_executable(test_eskin
    components/tactile/test_eskin.cpp
)
target_link_libraries(test_eskin PRIVATE sdk::tactile GTest::gtest_main)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    # sdk::tactile 以 -fno-rtti 编译，单测中实例化派生模板 ESkinMatrix<R, C> 需保持 RTTI 选项一致
    target_compile_options(test_eskin PRIVATE -Wall -Wextra -Werror -fno-rtti)
endif()
gtest_discover_tests(test_eskin TEST_PREFIX "sdk.tactile.")

# -----------------------------------------------------------------------------
# 11. Layer 2: 新增外设组件 (KTH7823 / TMC6460 / PWM Motor / NTC / Fan / RGB)
# -----------------------------------------------------------------------------
add_executable(test_new_hw_c
    components/periph/test_new_hw_c.c
)
target_link_libraries(test_new_hw_c PRIVATE sdk::encoder sdk::motor sdk::temperature sdk::periph)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_new_hw_c PRIVATE -Wall -Wextra -Werror -pedantic-errors)
endif()
add_test(NAME sdk.periph.hw_c11_compat COMMAND test_new_hw_c)

add_executable(test_new_periphs_noexcept
    components/periph/test_new_periphs_noexcept.cpp
)
target_link_libraries(test_new_periphs_noexcept
    PRIVATE
        sdk::encoder
        sdk::motor
        sdk::temperature
        sdk::periph
        sdk_internal_warnings
)
add_test(NAME sdk.periph.cxx17_noexcept COMMAND test_new_periphs_noexcept)

add_executable(test_new_periphs
    components/periph/test_new_periphs.cpp
)
target_link_libraries(test_new_periphs
    PRIVATE
        sdk::encoder
        sdk::motor
        sdk::temperature
        sdk::periph
        GTest::gtest_main
)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_new_periphs PRIVATE -Wall -Wextra -Werror)
endif()
gtest_discover_tests(test_new_periphs TEST_PREFIX "sdk.periph.")
