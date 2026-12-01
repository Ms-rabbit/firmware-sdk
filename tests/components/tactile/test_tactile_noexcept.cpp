/*!
    \file       test_tactile_noexcept.cpp
    \brief      编译门禁：在 -fno-exceptions -fno-rtti 下验证 sdk::tactile 全部公开头文件
*/

#include "sdk/tactile/eskin_hw.h"
#include "sdk/tactile/eskin_matrix.hpp"

namespace {

void dummyRow(void*, uint8_t) noexcept {}
void dummyCol(void*, uint8_t) noexcept {}

constexpr ESkinHwOps_t kOps = {nullptr, dummyRow, dummyCol, nullptr};

} // namespace

int main()
{
    sdk::tactile::ESkinMatrix<2U, 2U> skin{kOps, nullptr};
    if (!skin.init())
    {
        return 1;
    }
    for (uint8_t i = 0U; i < 4U; ++i)
    {
        skin.onSampleISR(1000U, 10U);
    }

    uint16_t                       frame[4]{};
    sdk::tactile::TactileFrameMeta meta{};
    if (!skin.readFrame(frame, 4U, &meta))
    {
        return 2;
    }
    return (meta.frame_seq == 1U) ? 0 : 3;
}
