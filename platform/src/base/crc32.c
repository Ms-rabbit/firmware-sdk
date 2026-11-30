/*!
    \file       crc32.c
    \brief      标准 IEEE 802.3 / ISO-HDLC CRC-32 校验实现
*/
#include "plat/base/crc32.h"

uint32_t Crc32_Update(uint32_t state, const uint8_t *data, size_t length)
{
    if ((data == NULL) || (length == 0U))
    {
        return state;
    }

    uint32_t crc = state;
    for (size_t i = 0U; i < length; ++i)
    {
        crc ^= (uint32_t)data[i];
        for (unsigned int bit = 0U; bit < 8U; ++bit)
        {
            crc = (crc >> 1U) ^ ((crc & 1U) ? UINT32_C(0xEDB88320) : 0U);
        }
    }
    return crc;
}

uint32_t Crc32_Compute(const uint8_t *data, size_t length)
{
    return Crc32_Final(Crc32_Update(Crc32_Init(), data, length));
}
