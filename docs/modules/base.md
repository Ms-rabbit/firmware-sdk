# 模块说明书：`plat::base`（基础原语与纯算法库）

- **CMake Target**：`plat::base`
- **头文件目录**：`platform/include/plat/base/`
- **语言兼容**：C11（`status.h` / `byte_order.h` / `crc32.h` / `sha256.h`）+ C++17（`time_wrap.hpp`）
- **外部依赖**：无（仅依赖 C/C++ 标准头文件 `<stdint.h>`、`<stddef.h>`、`<stdbool.h>`、`<string.h>`）

---

## 1. 模块职责与禁止边界

`plat::base` 是整个 SDK 依赖树的**最底层叶节点**，只收录**无状态、无生命周期、零硬件/零 OS 依赖**的基础算子：

- ✅ **允许收录**：统一通用状态码（`Status_t`）、安全端序序列化、标准检错/哈希算法（CRC-32 / SHA-256）、无符号时钟与序列号回绕比较。
- ❌ **严禁收录**：
  - 有状态容器或并发同步原语（请放 `plat::sync` / `plat::container`）；
  - 任何读取硬件定时器或 RTOS 时钟的代码（时间戳必须由外部参数传入）；
  - 任何通信协议号、板级 Flash 地址或产品业务常量。

---

## 2. API 速查表

### 2.1 `plat/base/byte_order.h`（全 `static inline`，零开销）

| 函数族 | 说明 |
| :--- | :--- |
| `ByteOrder_ReadLE{16,32,64}[S](const void *p)` | 任意对齐地址安全读取小端无符号 / 有符号整数 |
| `ByteOrder_WriteLE{16,32,64}[S](void *p, val)` | 任意对齐地址安全写入小端无符号 / 有符号整数 |
| `ByteOrder_ReadBE{16,32,64}[S](const void *p)` | 任意对齐地址安全读取大端无符号 / 有符号整数 |
| `ByteOrder_WriteBE{16,32,64}[S](void *p, val)` | 任意对齐地址安全写入大端无符号 / 有符号整数 |
| `ByteOrder_Make{LE,BE}{16,32}(...)` | 单字节拼装 16/32 位整数 |
| `ByteOrder_Swap{16,32,64}(val)` | 16/32/64 位端序字节翻转 |

### 2.2 `plat/base/crc32.h`（IEEE 802.3 / ISO-HDLC，多项式 `0xEDB88320`）

| 函数 | 说明 |
| :--- | :--- |
| `uint32_t Crc32_Compute(const uint8_t *data, size_t len)` | 一次性计算连续缓冲区 CRC-32（`"123456789"` → `0xCBF43926`） |
| `Crc32_Init()` / `Crc32_Update(state, data, len)` / `Crc32_Final(state)` | 流式分段计算接口，支持多块增量喂入 |

> 安全提示：CRC-32 仅用于传输/存储检错，不具备防篡改安全鉴权能力。

### 2.3 `plat/base/sha256.h`（FIPS 180-4，全静态零堆上下文）

| 函数 | 说明 |
| :--- | :--- |
| `void Sha256_Init(Sha256_Ctx_t *ctx)` | 初始化静态上下文（调用 `Final` 后复用前需重新 `Init`） |
| `void Sha256_Update(Sha256_Ctx_t *ctx, const uint8_t *data, size_t len)` | 增量喂入任意长度数据块 |
| `void Sha256_Final(Sha256_Ctx_t *ctx, uint8_t digest[32])` | 完成填充并输出 32 字节摘要 |
| `void Sha256_Compute(const uint8_t *data, size_t len, uint8_t digest[32])` | 一次性计算便捷入口 |

### 2.4 `plat/base/time_wrap.hpp`（C++17 `namespace plat::base`，全 `constexpr noexcept`）

| 函数 | 说明 |
| :--- | :--- |
| `isTimeDue(uint32_t now, uint32_t due)` | 半窗 `2^31` 回绕安全判定 `now >= due` |
| `elapsedSince(uint32_t now, uint32_t past)` | 32 位回绕安全流逝时间 `now - past` |
| `isExpired(uint32_t now, uint32_t start, uint32_t timeout)` | 判定自 `start` 起是否已超时 |
| `seqDiff16(uint16_t a, uint16_t b)` | 16 位序列号有符号差值（半窗 `±32767`） |
| `isSeqNewer16(uint16_t candidate, uint16_t reference)` | 判定 `candidate` 是否严格新于 `reference` |

### 2.5 `plat/base/status.h`（统一状态码，对齐 `STD-COD-EMB-001`）

| 符号 | 说明 |
| :--- | :--- |
| `Status_t` | `STATUS_OK (0x00)`、`STATUS_ERR_PARAM (0x01)`、`STATUS_ERR_TIMEOUT (0x02)`、`STATUS_ERR_BUSY (0x03)`、`STATUS_ERR_HARDWARE (0x04)`、`STATUS_ERR_RANGE (0x05)`、`STATUS_ERR_FAULT (0x06)` |
| `bool Status_IsOk(Status_t status)` | 纯内存判断是否成功（C++17 提供 `constexpr plat::base::isOk(...)` 与 `plat::base::Status` 别名） |
| `const char *Status_GetName(Status_t status)` | 获取驻留 `.rodata` 的静态状态名字符串（零堆分配） |

---

## 3. 使用示例

```cpp
#include "plat/base/byte_order.h"
#include "plat/base/crc32.h"
#include "plat/base/time_wrap.hpp"

void example(uint8_t* frame, uint32_t now_ms, uint32_t start_ms)
{
    ByteOrder_WriteLE32(frame + 1, 0x12345678U);
    const uint32_t crc = Crc32_Compute(frame, 5U);
    if (plat::base::isExpired(now_ms, start_ms, 500U))
    {
        (void)crc;
    }
}
```

## 4. 单元测试验证

本模块对应 3 个 CTest 门禁测试项：
- `plat.base.c11_compat`：纯 C11 (`-std=c11 -pedantic-errors -Werror`) 编译与运行校验；
- `plat.base.cxx17_noexcept`：C++17 (`-fno-exceptions -fno-rtti -Werror`) 头文件编译与 `static_assert` 校验；
- `plat.base.*`：GoogleTest 端序非对齐、CRC32 标准向量、SHA256 NIST 向量与 32/16 位回绕边界测试。
