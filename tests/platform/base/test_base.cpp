/*!
    \file       test_base.cpp
    \brief      GoogleTest 单元测试：plat::base (ByteOrder / Crc32 / Sha256 / TimeWrap)
*/
#include <gtest/gtest.h>

#include "plat/base/byte_order.h"
#include "plat/base/crc32.h"
#include "plat/base/sha256.h"
#include "plat/base/status.h"
#include "plat/base/time_wrap.hpp"

#include <array>
#include <cstdint>
#include <cstring>
#include <string>

namespace {

std::string toHex(const uint8_t* bytes, std::size_t len)
{
    static constexpr char kHex[] = "0123456789abcdef";
    std::string           out;
    out.reserve(len * 2U);
    for (std::size_t i = 0U; i < len; ++i)
    {
        out.push_back(kHex[(bytes[i] >> 4U) & 0x0FU]);
        out.push_back(kHex[bytes[i] & 0x0FU]);
    }
    return out;
}

} // namespace

/* =========================================================================
 * 1. ByteOrder 端序与非对齐访问测试
 * ========================================================================= */
TEST(ByteOrderTest, LittleEndianUnalignedReadWrite)
{
    uint8_t  buf[16]{};
    uint8_t* p = buf + 1; /* 奇数非对齐地址 */

    ByteOrder_WriteLE16(p, 0x1234U);
    EXPECT_EQ(p[0], 0x34U);
    EXPECT_EQ(p[1], 0x12U);
    EXPECT_EQ(ByteOrder_ReadLE16(p), 0x1234U);

    ByteOrder_WriteLE16S(p, -12345);
    EXPECT_EQ(ByteOrder_ReadLE16S(p), -12345);

    ByteOrder_WriteLE32(p, 0x12345678U);
    EXPECT_EQ(p[0], 0x78U);
    EXPECT_EQ(p[3], 0x12U);
    EXPECT_EQ(ByteOrder_ReadLE32(p), 0x12345678U);

    ByteOrder_WriteLE32S(p, -987654321);
    EXPECT_EQ(ByteOrder_ReadLE32S(p), -987654321);

    ByteOrder_WriteLE64(p, 0x0123456789ABCDEFULL);
    EXPECT_EQ(p[0], 0xEFU);
    EXPECT_EQ(p[7], 0x01U);
    EXPECT_EQ(ByteOrder_ReadLE64(p), 0x0123456789ABCDEFULL);

    ByteOrder_WriteLE64S(p, -0x0123456789ABCDLL);
    EXPECT_EQ(ByteOrder_ReadLE64S(p), -0x0123456789ABCDLL);
}

TEST(ByteOrderTest, BigEndianUnalignedReadWrite)
{
    uint8_t  buf[16]{};
    uint8_t* p = buf + 3; /* 奇数非对齐地址 */

    ByteOrder_WriteBE16(p, 0x1234U);
    EXPECT_EQ(p[0], 0x12U);
    EXPECT_EQ(p[1], 0x34U);
    EXPECT_EQ(ByteOrder_ReadBE16(p), 0x1234U);

    ByteOrder_WriteBE16S(p, -2048);
    EXPECT_EQ(ByteOrder_ReadBE16S(p), -2048);

    ByteOrder_WriteBE32(p, 0x12345678U);
    EXPECT_EQ(p[0], 0x12U);
    EXPECT_EQ(p[3], 0x78U);
    EXPECT_EQ(ByteOrder_ReadBE32(p), 0x12345678U);

    ByteOrder_WriteBE32S(p, -123456789);
    EXPECT_EQ(ByteOrder_ReadBE32S(p), -123456789);

    ByteOrder_WriteBE64(p, 0x0123456789ABCDEFULL);
    EXPECT_EQ(p[0], 0x01U);
    EXPECT_EQ(p[7], 0xEFU);
    EXPECT_EQ(ByteOrder_ReadBE64(p), 0x0123456789ABCDEFULL);

    ByteOrder_WriteBE64S(p, -0x0011223344556677LL);
    EXPECT_EQ(ByteOrder_ReadBE64S(p), -0x0011223344556677LL);
}

TEST(ByteOrderTest, MakeAndSwapUtilities)
{
    EXPECT_EQ(PLAT_BYTE_ORDER_VERSION, 1U);
    EXPECT_EQ(ByteOrder_MakeLE16(0x34U, 0x12U), 0x1234U);
    EXPECT_EQ(ByteOrder_MakeLE32(0x78U, 0x56U, 0x34U, 0x12U), 0x12345678U);
    EXPECT_EQ(ByteOrder_MakeBE16(0x12U, 0x34U), 0x1234U);
    EXPECT_EQ(ByteOrder_MakeBE32(0x12U, 0x34U, 0x56U, 0x78U), 0x12345678U);

    EXPECT_EQ(ByteOrder_Swap16(0x1234U), 0x3412U);
    EXPECT_EQ(ByteOrder_Swap32(0x12345678U), 0x78563412U);
    EXPECT_EQ(ByteOrder_Swap64(0x0123456789ABCDEFULL), 0xEFCDAB8967452301ULL);
}

/* =========================================================================
 * 2. Crc32 标准校验向量与流式分段测试
 * ========================================================================= */
TEST(Crc32Test, StandardCheckVectorAndEdgeCases)
{
    EXPECT_EQ(Crc32_Compute(nullptr, 0U), 0x00000000U);

    const uint8_t vec[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    EXPECT_EQ(Crc32_Compute(vec, sizeof(vec)), 0xCBF43926U);
}

TEST(Crc32Test, StreamingUpdateMatchesOneShot)
{
    const char* text = "finger-hand-firmware-sdk-crc32-streaming-check";
    const auto* data = reinterpret_cast<const uint8_t*>(text);
    const std::size_t len = std::strlen(text);

    const uint32_t expected = Crc32_Compute(data, len);

    uint32_t st = Crc32_Init();
    st          = Crc32_Update(st, nullptr, 0U);
    for (std::size_t i = 0U; i < len; i += 5U)
    {
        const std::size_t chunk = ((len - i) < 5U) ? (len - i) : 5U;
        st                      = Crc32_Update(st, data + i, chunk);
    }
    EXPECT_EQ(Crc32_Final(st), expected);
}

/* =========================================================================
 * 3. Sha256 NIST FIPS 180-4 标准向量与跨块边界流式测试
 * ========================================================================= */
TEST(Sha256Test, NistStandardVectors)
{
    uint8_t digest[PLAT_SHA256_DIGEST_SIZE]{};

    /* 向量 1: 空串 "" */
    Sha256_Compute(nullptr, 0U, digest);
    EXPECT_EQ(toHex(digest, sizeof(digest)),
              "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");

    /* 向量 2: "abc" */
    const uint8_t abc[] = {'a', 'b', 'c'};
    Sha256_Compute(abc, sizeof(abc), digest);
    EXPECT_EQ(toHex(digest, sizeof(digest)),
              "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");

    /* 向量 3: 56 字节边界测试（触发多块填充） */
    const char* msg56 = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
    Sha256_Compute(reinterpret_cast<const uint8_t*>(msg56), std::strlen(msg56), digest);
    EXPECT_EQ(toHex(digest, sizeof(digest)),
              "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
}

TEST(Sha256Test, ChunkedUpdateMatchesOneShotAcrossBlockBoundary)
{
    std::array<uint8_t, 200> payload{};
    for (std::size_t i = 0U; i < payload.size(); ++i)
    {
        payload[i] = static_cast<uint8_t>((i * 37U + 13U) & 0xFFU);
    }

    uint8_t expected[PLAT_SHA256_DIGEST_SIZE]{};
    Sha256_Compute(payload.data(), payload.size(), expected);

    Sha256_Ctx_t ctx{};
    Sha256_Init(&ctx);
    Sha256_Update(&ctx, nullptr, 0U);
    for (std::size_t i = 0U; i < payload.size(); i += 7U)
    {
        const std::size_t chunk = ((payload.size() - i) < 7U) ? (payload.size() - i) : 7U;
        Sha256_Update(&ctx, payload.data() + i, chunk);
    }
    uint8_t actual[PLAT_SHA256_DIGEST_SIZE]{};
    Sha256_Final(&ctx, actual);

    EXPECT_EQ(std::memcmp(actual, expected, PLAT_SHA256_DIGEST_SIZE), 0);
}

/* =========================================================================
 * 4. TimeWrap 32-bit 与 16-bit 回绕安全边界测试
 * ========================================================================= */
TEST(TimeWrapTest, ThirtyTwoBitWraparoundSemantics)
{
    EXPECT_TRUE(plat::base::isTimeDue(100U, 100U));
    EXPECT_TRUE(plat::base::isTimeDue(101U, 100U));
    EXPECT_FALSE(plat::base::isTimeDue(99U, 100U));

    /* 跨越 0xFFFFFFFF -> 0x00000000 边界 */
    EXPECT_TRUE(plat::base::isTimeDue(0x00000005U, 0xFFFFFFFBU));
    EXPECT_FALSE(plat::base::isTimeDue(0xFFFFFFFAU, 0x00000005U));

    EXPECT_EQ(plat::base::elapsedSince(0x00000005U, 0xFFFFFFFBU), 10U);
    EXPECT_FALSE(plat::base::isExpired(0x00000004U, 0xFFFFFFFBU, 10U));
    EXPECT_TRUE(plat::base::isExpired(0x00000005U, 0xFFFFFFFBU, 10U));
}

TEST(TimeWrapTest, SixteenBitSequenceWraparoundSemantics)
{
    EXPECT_EQ(plat::base::seqDiff16(0x0002U, 0xFFFEU), 4);
    EXPECT_EQ(plat::base::seqDiff16(0xFFFEU, 0x0002U), -4);
    EXPECT_TRUE(plat::base::isSeqNewer16(0x0002U, 0xFFFEU));
    EXPECT_FALSE(plat::base::isSeqNewer16(0xFFFEU, 0x0002U));
    EXPECT_FALSE(plat::base::isSeqNewer16(100U, 100U));
}

/* =========================================================================
 * 5. Status_t 公共统一状态码测试
 * ========================================================================= */
TEST(StatusTest, StandardErrorCodesAndHelpers) {
    EXPECT_EQ(static_cast<int>(STATUS_OK), 0x00);
    EXPECT_EQ(static_cast<int>(STATUS_ERR_PARAM), 0x01);
    EXPECT_EQ(static_cast<int>(STATUS_ERR_TIMEOUT), 0x02);
    EXPECT_EQ(static_cast<int>(STATUS_ERR_BUSY), 0x03);
    EXPECT_EQ(static_cast<int>(STATUS_ERR_HARDWARE), 0x04);
    EXPECT_EQ(static_cast<int>(STATUS_ERR_RANGE), 0x05);
    EXPECT_EQ(static_cast<int>(STATUS_ERR_FAULT), 0x06);

    EXPECT_TRUE(Status_IsOk(STATUS_OK));
    EXPECT_TRUE(plat::base::isOk(STATUS_OK));
    EXPECT_FALSE(Status_IsOk(STATUS_ERR_PARAM));
    EXPECT_FALSE(plat::base::isOk(STATUS_ERR_BUSY));
    EXPECT_FALSE(Status_IsOk(STATUS_ERR_RANGE));
    EXPECT_FALSE(plat::base::isOk(STATUS_ERR_FAULT));

    EXPECT_STREQ(Status_GetName(STATUS_OK), "OK");
    EXPECT_STREQ(Status_GetName(STATUS_ERR_PARAM), "ERR_PARAM");
    EXPECT_STREQ(Status_GetName(STATUS_ERR_TIMEOUT), "ERR_TIMEOUT");
    EXPECT_STREQ(Status_GetName(STATUS_ERR_BUSY), "ERR_BUSY");
    EXPECT_STREQ(Status_GetName(STATUS_ERR_HARDWARE), "ERR_HARDWARE");
    EXPECT_STREQ(Status_GetName(STATUS_ERR_RANGE), "ERR_RANGE");
    EXPECT_STREQ(Status_GetName(STATUS_ERR_FAULT), "ERR_FAULT");
    EXPECT_STREQ(Status_GetName(static_cast<Status_t>(0xFF)), "ERR_UNKNOWN");
}
