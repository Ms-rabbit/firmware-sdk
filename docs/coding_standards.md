# Firmware SDK 命名与嵌入式编码规范

本规范只保留影响可读性、跨平台编译与内存安全的最小核心规则。

---

## 1. 文件与目录命名

| 类别 | 规范 | 示例 |
| :--- | :--- | :--- |
| 目录名 | 全小写 `snake_case` | `platform/include/plat/base/` |
| 纯 C 文件（Bootloader/C 驱动共用） | `snake_case.h` / `snake_case.c` | `byte_order.h`、`crc32.c`、`sha256.c` |
| C++17 文件 | `snake_case.hpp` / `snake_case.cpp` | `time_wrap.hpp`、`seq_lock.hpp` |
| 公开头文件引用 | 必须带顶层前缀 `"plat/..."` 或 `"sdk/..."` | `#include "plat/base/crc32.h"` |
| C 头文件保护宏 | `PLAT_<MODULE>_<FILE>_H` / `SDK_<MODULE>_<FILE>_H` | `PLAT_BASE_CRC32_H` |
| C++ 头文件保护 | `#pragma once` | — |

---

## 2. 符号与命名空间规范

### C++17 模块
- **根命名空间**：Layer 1 使用 `plat::<module>`（如 `plat::base`、`plat::comm`）；Layer 2 使用 `sdk::<module>`（如 `sdk::motion`）。
- **类 / 结构体 / 枚举**：`PascalCase`，具体实现类默认标注 `final`（无隐式继承开销）。
- **函数与方法**：`camelCase`（如 `isTimeDue`、`pollRx`）。
- **常量**：`kPascalCase`（如 `kMaxData`）。
- **类成员变量**：`snake_case_` 尾下划线（如 `tx_state_`）。
- **禁用隐藏单例**：有状态业务类通过构造函数注入依赖，确保可在 PC 栈上多实例测试。

### 纯 C11 模块
- 所有 `.h` 头文件必须包裹 `#ifdef __cplusplus extern "C" { #endif`。
- 公开函数采用 `Module_Action()`（如 `ByteOrder_ReadLE32`、`Crc32_Compute`、`Sha256_Init`）。
- 公开结构体/枚举采用 `Module_Name_t`（如 `Sha256_Ctx_t`）。
- 纯 C 头文件必须通过 `gcc -std=c11 -Wall -Wextra -Werror -pedantic-errors` 校验。

---

## 3. 嵌入式四条工程底线

1. **零动态内存分配**：严禁 `malloc` / `free` / `new` / `delete` / `std::vector` / `std::string` 进入库源码（仅 `tests/` 中的 PC 测试代码允许使用 STL 辅助断言）。
2. **零异常与零 RTTI**：所有 C++ 库源码必须通过 `-std=c++17 -fno-exceptions -fno-rtti`。
3. **零警告门禁**：所有库 Target 强制开启 `-Wall -Wextra -Werror`。
4. **明确状态与边界**：
   - 无状态纯算法放自由函数或 `namespace` 函数（不包装成多余工具类）；
   - 配置表与查找表声明为 `static const` / `constexpr` 驻留 Flash `.rodata`（0 字节 SRAM）。
