# Firmware SDK 命名与嵌入式编码规范

> **权威基线**：对齐团队通用规范 `documentation_standards`（`STD-COD-EMB-001` 编码规范、`STD-DES-EMB-002` 模块设计规范）。  
> **目录与分层边界**：文件目录结构维持本仓库既有两层架构（`platform/` Layer 1 + `components/` Layer 2），符号命名、动词语义、格式与安全底线严格与团队规范对齐。

---

## 1. 文件与目录命名（沿用 SDK 既有结构）

| 类别 | 规范 | 示例 |
| :--- | :--- | :--- |
| 目录名 | 全小写 `snake_case` | `platform/include/plat/base/` |
| 纯 C11 文件（Bootloader / C 驱动共用） | `snake_case.h` / `snake_case.c` | `status.h`、`byte_order.h`、`crc32.c` |
| C++17 文件 | `snake_case.hpp` / `snake_case.cpp` | `time_wrap.hpp`、`seq_lock.hpp` |
| 公开头文件引用 | 必须带顶层前缀 `"plat/..."` 或 `"sdk/..."` | `#include "plat/base/status.h"` |
| C 头文件保护宏 | `PLAT_<MODULE>_<FILE>_H` / `SDK_<MODULE>_<FILE>_H` | `PLAT_BASE_STATUS_H` |
| C++ 头文件保护 | `#pragma once` | — |

---

## 2. 标识符命名规范（C11 严格对齐 + C++17 映射规则）

### 2.1 纯 C11 模块（严格对齐 `STD-COD-EMB-001`）
| 语法实体 | 命名规则 | 示例 | 约束 |
| :--- | :--- | :--- | :--- |
| **公共导出函数** | `Module_VerbNoun_unit()`（`PascalCase` + 模块前缀） | `Status_GetName()`、`Motor_SetTargetAngle_deg()` | 所有 `.h` 必须包 `#ifdef __cplusplus extern "C"` |
| **私有静态函数** | `module_verbNoun()`（小写模块前缀 + `_` + `camelCase`） | `motor_calculatePwmDuty()` | 必须加 `static`，仅本 `.c` 可见 |
| **普通局部变量** | `snake_case`（物理量带单位后缀） | `measured_current_ma` | 定义时必须显式初始化 |
| **文件级静态变量** | `s_` + `snake_case` | `s_actuator_state` | 必须加 `static`（SDK 库源码严禁私藏跨实例全局状态） |
| **跨模块全局变量** | `g_` + `snake_case` | `g_system_power_mode` | SDK 库内原则禁止 |
| **宏定义 / 常量** | `UPPER_SNAKE_CASE` | `STORAGE_BLOCK_PAYLOAD_MAX` | 参数宏所有形参必须加括号保护 |
| **用户自定义类型** | `PascalCase` + `_t` | `Status_t`、`MotorConfig_t` | 新类型不加多余下划线（存量 `StorageBlock_Config_t` 保持兼容） |

### 2.2 C++17 模块映射规则
| 语法实体 | 命名规则 | 示例 | 说明 |
| :--- | :--- | :--- | :--- |
| **根命名空间** | `plat::<module>` / `sdk::<module>` | `plat::comm`、`sdk::motion` | 由命名空间替代 C 的 `Module_` 前缀 |
| **类 / 结构体 / 枚举** | `PascalCase`（不加 `_t`） | `Joint`、`MotorState`、`SendResult` | 具体实现类默认标注 `final` |
| **成员函数 / 自由函数** | `camelCase`（物理量带单位后缀） | `setTargetAngle_deg()`、`poll()` | 必须遵守第 4 节 8 大动词族语义 |
| **常量（`constexpr` / `static const`）** | **`kPascalCase`** | `kMaxData`、`kAdcMidLsb` | 团队选定统一使用 `kPascalCase` |
| **类成员变量** | `snake_case_`（尾下划线） | `tx_state_`、`zero_offset_urad_` | 必须给类内默认初值 |
| **实例存储模式** | 调用者持有（零库内全局实例） | 栈 / 板卡装配层声明对象并注入 `*_hw.h` | 符合 `STD-DES-EMB-002` §3 允许的调用者持有上下文模式 |

---

## 3. 物理量单位与统一返回码契约

### 3.1 物理量单位后缀（强制）
所有表示物理量的变量、结构体成员、函数形参及常量必须显式带单位后缀：
- **时间 / 周期**：`_ms`、`_us`、`_s`（如 `timeout_ms`、`period_us`）
- **角度 / 弧度**：`_deg`、`_rad`、`_urad`（如 `target_angle_deg`、`position_urad`）
- **角速度**：`_rpm`、`_rad_s`、`_deg_s`、`_urad_s`
- **电气量**：`_mv`、`_v`、`_ma`、`_a`
- **力矩 / 力**：`_nm`、`_mnm`、`_unm`、`_n`

### 3.2 返回码规范（统一 `Status_t` + 允许专用 `enum class`）
1. **常规可失败公共接口**：统一使用 [plat/base/status.h](../platform/include/plat/base/status.h) 定义的 `Status_t`（`STATUS_OK`、`STATUS_ERR_PARAM`、`STATUS_ERR_TIMEOUT`、`STATUS_ERR_BUSY`、`STATUS_ERR_HARDWARE`、`STATUS_ERR_RANGE`、`STATUS_ERR_FAULT`），禁止返回裸整型 `-1 / 0 / 1`。
2. **专用强类型枚举例外**：若某领域需要表达细粒度业务状态分流（如电机调度 `sdk::motor::SendResult` 区分 `Queued`/`Overwritten`/`Dropped`/`Blocked`/`Expired`），允许定义领域专用强类型 `enum class`，并必须在模块文档中写明每种返回值的处理契约。
3. **只读查询与无失败函数**：查询值、`bool` 谓词（如 `isOnline()`）与无失败 `void` 函数保留对应返回类型。

---

## 4. 嵌入式 8 大标准动词族契约（对齐 `STD-COD-EMB-001` §3.1）

函数命名必须直接传达**耗时属性、是否访问硬件与是否可进 ISR**：

| 动词族 | 标准动词 | 语义红线 |
| :--- | :--- | :--- |
| **1. 生命周期** | `Init` / `Deinit` / `Reset` / `Start` / `Stop` | `Init` 仅上电一次；`Reset` 为 $O(1)$ 纯内存状态复位；`Start`/`Stop` 控运行启停 |
| **2. 数据访问** | `Get` / `Set` vs `Read` / `Write` | **`Get`/`Set` 必须是 $O(1)$ 纯内存无阻塞**；**`Read`/`Write` 专指硬件 I/O、总线或 Flash 访问** |
| **3. 采集与时基** | `Sample` / `Snapshot` / `Tick` / `Poll` | `Sample` 物理采样；`Snapshot` 临界区多通道原子打包；`Tick` 周期推进；`Poll` 非阻塞轮询 |
| **4. 通信与队列** | `Transmit` / `Receive` / `Push` / `Pop` / `Next` | `Push`/`Pop` 仅用于 FIFO/环形队列 |
| **5. 绑定注入** | `Bind` | 初始化期依赖/回调注入（避免混用 `Attach`/`Inject`） |
| **6. 格式转换** | `Encode` / `Decode` / `Format` | 编解码用 `Encode`/`Decode`；文本格式化 `Format` 严禁进 ISR |
| **7. 权限与执行** | `Enable` / `Disable` / `Open` / `Close` | `Enable`/`Disable` 为执行器电气使能/失能；`Open`/`Close` 为逻辑会话控制 |

> **新老代码收敛策略**：所有**新增接口与新模块必须严格执行**上述 8 大动词族（严禁再把纯内存读取命名为 `read*`，严禁引入 `fetch`/`setup`/`run`/`process` 等模糊动词）。既有历史接口（如 `IMotorDriver::readState`、`ESkinMatrixBase::readFrame`、`Joint::update`）暂不做破坏性改名，待大版本升级时统一收敛。

---

## 5. 嵌入式工程底线与自动化门禁

1. **格式统一自动化**：全仓使用根目录 [.clang-format](../.clang-format)（与团队模板一致），Review 中不讨论格式；CI 仅校验增量改动行（本地执行 `git clang-format origin/master`）。
2. **零动态内存分配**：严禁 `malloc` / `free` / `calloc` / `realloc` / 堆 `new` / `delete` / `std::vector` / `std::string` 进入库源码（由 CI 源码扫描 + ARM `nm` 二进制符号审计双重强门禁拦截）。
3. **零异常与零 RTTI**：所有 C++ 库源码强制 `-std=c++17 -fno-exceptions -fno-rtti`。
4. **严格零警告门禁**：所有库 Target 强制开启 `-Wall -Wextra -Werror -Wshadow -Wundef -Wvla`（纯 C 目标额外开启 `-Wstrict-prototypes`，C 兼容门禁单测开启 `-pedantic-errors`）。
5. **类型与防御安全**：确定位宽数据使用 `<stdint.h>`；局部变量定义时显式初始化；指针入参按契约判空，只读指针加 `const`；单精度浮点常量带 `f` 后缀；常量配置表使用 `static const` / `constexpr` 驻留 `.rodata`。
