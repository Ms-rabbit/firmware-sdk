/*!
    \file       fake_strain_hw.hpp
    \brief      零全局状态的电桥应变片 ADC/DAC 物理仿真器（供 PC 单元测试使用）
*/
#pragma once

#include "sdk/strain/strain_hw.h"
#include <array>
#include <cstdint>

namespace test {

class FakeStrainHw final {
public:
    static constexpr uint8_t kMaxChannels = 8U;

    bool                            init_ok{true};
    bool                            fail_dac_write{false};
    bool                            fail_adc_read{false};
    uint32_t                        total_delay_ms{0U};
    std::array<int32_t, kMaxChannels>  base_adc{2800, 1500, 2300, 1900, 2048, 2048, 2048, 2048};
    std::array<uint16_t, kMaxChannels> dac_bias{2048U, 2048U, 2048U, 2048U, 2048U, 2048U, 2048U, 2048U};

    uint16_t computeAdc(uint8_t ch) const
    {
        if (ch >= kMaxChannels)
        {
            return 0U;
        }
        /* 反相电桥平衡模型：提高 DAC 偏置使 ADC 读数下降，dac == base_adc 时精确收敛至 2048 LSB */
        int32_t val = base_adc[ch] - (static_cast<int32_t>(dac_bias[ch]) - 2048);
        if (val < 0)
        {
            val = 0;
        }
        else if (val > 4095)
        {
            val = 4095;
        }
        return static_cast<uint16_t>(val);
    }

    static bool opInit(void* ctx)
    {
        return static_cast<FakeStrainHw*>(ctx)->init_ok;
    }

    static bool opGetRawAdc(void* ctx, uint8_t channel, uint16_t* p_raw_adc_lsb)
    {
        auto* self = static_cast<FakeStrainHw*>(ctx);
        if (self->fail_adc_read || (channel >= kMaxChannels) || (p_raw_adc_lsb == nullptr))
        {
            return false;
        }
        *p_raw_adc_lsb = self->computeAdc(channel);
        return true;
    }

    static bool opSetDacBias(void* ctx, uint8_t channel, uint16_t dac_bias_lsb)
    {
        auto* self = static_cast<FakeStrainHw*>(ctx);
        if (self->fail_dac_write || (channel >= kMaxChannels))
        {
            return false;
        }
        self->dac_bias[channel] = dac_bias_lsb;
        return true;
    }

    static void opDelayMs(void* ctx, uint32_t ms)
    {
        static_cast<FakeStrainHw*>(ctx)->total_delay_ms += ms;
    }

    static constexpr StrainHwOps_t kOps = {
        &FakeStrainHw::opInit,
        &FakeStrainHw::opGetRawAdc,
        &FakeStrainHw::opSetDacBias,
        &FakeStrainHw::opDelayMs,
    };
};

} // namespace test
