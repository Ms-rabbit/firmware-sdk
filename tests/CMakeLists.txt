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
