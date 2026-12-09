/*!
    \file       test_base_noexcept.cpp
    \brief      C++17 (-fno-exceptions -fno-rtti -Wall -Wextra -Werror) 头文件编译门禁校验
*/
#include "plat/base/byte_order.h"
#include "plat/base/crc32.h"
#include "plat/base/sha256.h"
#include "plat/base/status.h"
#include "plat/base/time_wrap.hpp"
#include <cstdio>

static_assert(plat::base::isTimeDue(0x00000010U, 0xFFFFFFF0U),
              "wraparound isTimeDue constexpr failed");
static_assert(plat::base::elapsedSince(0x00000005U, 0xFFFFFFFBU) == 10U,
              "wraparound elapsedSince constexpr failed");
static_assert(plat::base::isExpired(0x00000005U, 0xFFFFFFFBU, 10U),
              "wraparound isExpired constexpr failed");
static_assert(plat::base::seqDiff16(0x0002U, 0xFFFEU) == 4,
              "wraparound seqDiff16 constexpr failed");
static_assert(plat::base::isSeqNewer16(0x0002U, 0xFFFEU),
              "wraparound isSeqNewer16 constexpr failed");
static_assert(plat::base::isOk(STATUS_OK), "Status_t OK constexpr failed");
static_assert(!plat::base::isOk(STATUS_ERR_TIMEOUT), "Status_t error constexpr failed");

int main() {
    const uint8_t sample[3] = {'a', 'b', 'c'};
    const uint32_t crc = Crc32_Compute(sample, sizeof(sample));
    uint8_t digest[PLAT_SHA256_DIGEST_SIZE]{};
    Sha256_Compute(sample, sizeof(sample), digest);

    std::printf("PASS: test_base_noexcept (crc=0x%08X, sha0=0x%02X)\n",
                static_cast<unsigned int>(crc), static_cast<unsigned int>(digest[0]));
    return 0;
}
