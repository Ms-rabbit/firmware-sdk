/*!
    \file       fake_flash_hw.hpp
    \brief      零全局状态的内存 NOR Flash 硬件仿真器（供 PC 单元测试使用）
    \details    模拟真实 MCU NOR Flash 约束：
                1. 擦除后全 0xFF，仅允许 8 字节对齐双字编程且目标必须全 0xFF（禁止重复编程）；
                2. 支持记录擦除/编程/会话平衡计数、单字节篡改与 IO 故障注入。
*/
#pragma once

#include "plat/storage/storage_hw.h"
#include <cstdint>
#include <cstring>
#include <vector>

namespace test {

class FakeFlashHw final {
public:
    uint32_t             base_addr{0x0807D000U};
    uint32_t             erase_block_size{4096U};
    std::vector<uint8_t> memory{};

    uint32_t erase_count{0U};
    uint32_t program_count{0U};
    int      read_session_depth{0};
    int      write_session_depth{0};

    bool fail_next_read{false};
    bool fail_next_program{false};
    bool fail_next_erase{false};

    explicit FakeFlashHw(uint32_t base = 0x0807D000U, uint32_t total_bytes = 12288U, uint32_t erase_unit = 4096U)
        : base_addr(base),
          erase_block_size(erase_unit),
          memory(total_bytes, 0xFFU)
    {
    }

    void reset()
    {
        std::fill(memory.begin(), memory.end(), 0xFFU);
        erase_count         = 0U;
        program_count       = 0U;
        read_session_depth  = 0;
        write_session_depth = 0;
        fail_next_read      = false;
        fail_next_program   = false;
        fail_next_erase     = false;
    }

    void corruptByte(uint32_t addr, uint8_t xor_mask)
    {
        if ((addr >= base_addr) && ((addr - base_addr) < memory.size()))
        {
            memory[addr - base_addr] ^= xor_mask;
        }
    }

    void rawWrite(uint32_t addr, const void* src, uint32_t len)
    {
        if ((addr >= base_addr) && ((addr - base_addr + len) <= memory.size()))
        {
            std::memcpy(&memory[addr - base_addr], src, len);
        }
    }

    static void opBeginRead(void* ctx)
    {
        static_cast<FakeFlashHw*>(ctx)->read_session_depth++;
    }

    static void opEndRead(void* ctx)
    {
        static_cast<FakeFlashHw*>(ctx)->read_session_depth--;
    }

    static void opBeginWrite(void* ctx)
    {
        static_cast<FakeFlashHw*>(ctx)->write_session_depth++;
    }

    static void opEndWrite(void* ctx)
    {
        static_cast<FakeFlashHw*>(ctx)->write_session_depth--;
    }

    static int opRead(void* ctx, uint32_t addr, void* dst, uint32_t len)
    {
        auto* self = static_cast<FakeFlashHw*>(ctx);
        if (self->fail_next_read)
        {
            self->fail_next_read = false;
            return -1;
        }
        if ((dst == nullptr) || (addr < self->base_addr) || ((addr - self->base_addr + len) > self->memory.size()))
        {
            return -1;
        }
        std::memcpy(dst, &self->memory[addr - self->base_addr], len);
        return 0;
    }

    static int opProgram8(void* ctx, uint32_t addr, uint64_t value)
    {
        auto* self = static_cast<FakeFlashHw*>(ctx);
        if (self->fail_next_program)
        {
            self->fail_next_program = false;
            return -1;
        }
        if (((addr % 8U) != 0U) || (addr < self->base_addr) || ((addr - self->base_addr + 8U) > self->memory.size()))
        {
            return -1;
        }
        const uint32_t off = addr - self->base_addr;
        for (uint32_t i = 0U; i < 8U; ++i)
        {
            if (self->memory[off + i] != 0xFFU)
            {
                return -1; /* 模拟真实 NOR Flash 禁止对非 0xFF 双字重复编程 */
            }
        }
        for (uint32_t i = 0U; i < 8U; ++i)
        {
            self->memory[off + i] = static_cast<uint8_t>(value >> (8U * i));
        }
        self->program_count++;
        return 0;
    }

    static int opEraseBlock(void* ctx, uint32_t addr)
    {
        auto* self = static_cast<FakeFlashHw*>(ctx);
        if (self->fail_next_erase)
        {
            self->fail_next_erase = false;
            return -1;
        }
        if ((addr < self->base_addr) || (((addr - self->base_addr) % self->erase_block_size) != 0U))
        {
            return -1;
        }
        const uint32_t off = addr - self->base_addr;
        uint32_t       len = self->erase_block_size;
        if ((off + len) > self->memory.size())
        {
            return -1;
        }
        std::fill_n(self->memory.begin() + static_cast<std::ptrdiff_t>(off), len, static_cast<uint8_t>(0xFFU));
        self->erase_count++;
        return 0;
    }

    static constexpr StorageHwOps_t kOps = {
        &FakeFlashHw::opBeginRead,
        &FakeFlashHw::opEndRead,
        &FakeFlashHw::opBeginWrite,
        &FakeFlashHw::opEndWrite,
        &FakeFlashHw::opRead,
        &FakeFlashHw::opProgram8,
        &FakeFlashHw::opEraseBlock,
    };
};

} // namespace test
