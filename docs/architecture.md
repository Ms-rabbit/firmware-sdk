# Firmware SDK 架构设计与接入指南

## 1. 为什么建独立 SDK 仓？

在多板卡并行研发中，如果每块板卡各复制一份基础库、通信调度和器件驱动，必然导致：
- 同一份算法/驱动在多个板卡里各自漂移、修了一个漏了三个；
- 底层驱动不小心耦合上层全局黑板或具体芯片引脚，换板时无法复用；
- 业务逻辑无法脱离芯片在 PC 上做回归测试。

本仓库将 **Layer 1（跨项目通用平台底座 `platform/`）** 与 **Layer 2（产品线共享组件 `components/`）** 统一沉淀为一个带版本 Tag 的 SDK 仓库；各板卡仓库只负责 **Layer 3（芯片外设 BSP + 板级配置表 + 任务装配）**，并通过唯一 Submodule 锁定 SDK 稳定 Tag。

---

## 2. 两层目录结构与严格依赖规则

```text
firmware-sdk/
├── CMakeLists.txt
├── CMakePresets.json
├── platform/                      # Layer 1: 跨项目通用底座（仅依赖 C/C++ 标准库）
│   ├── CMakeLists.txt
│   ├── include/plat/<module>/     # 头文件统一前缀 "plat/..."
│   └── src/<module>/
├── components/                    # Layer 2: 产品线共享组件（单向依赖 plat::*）
│   ├── CMakeLists.txt
│   ├── include/sdk/<module>/      # 头文件统一前缀 "sdk/..."
│   └── src/<module>/
├── third_party/
│   └── googletest/                # 仅 PC 单测构建加载，MCU 编译不引入
├── docs/                          # 架构、编码规范与模块契约卡片
└── tests/                         # 对应 platform/ 与 components/ 的独立 PC 单测
```

### 四条铁律（由 CMake Target 与单测强制兜底）
1. **依赖只允许向下**：`board/app → components → platform → C/C++ std`。`platform/` 下的 CMake Target 绝不链接 `components/`。
2. **绝不触碰芯片寄存器**：整个 `firmware-sdk` 禁止出现 `gd32*.h`、`stm32*.h`、`bsp_*.h`；所有硬件访问必须抽象为纯 C 操作函数表（`*_hw.h`）或极简虚接口。
3. **零库内全局实例**：所有外设驱动与总线中间件只提供类型/类定义，**SDK 内部严禁声明全局或文件级静态实例**；实例一律由板卡主程序装配层按拓扑声明并注入 `*_HwOps_t + void *ctx`。
4. **每迁入一个模块，必须同步带齐 3 件套**：`代码 + docs/modules/<name>.md + tests/ 宿主机单测`。

---

## 3. 板卡项目如何接入本 SDK？

### 方式 A：CMake 工程接入（推荐）
在板卡项目根 `CMakeLists.txt` 中关闭 SDK 宿主机测试开关后引入子目录，按需链接目标库：

```cmake
set(SDK_BUILD_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory(sdk)

# Bootloader（纯 C）只链接需要的最小底座：
target_link_libraries(boot_elf PRIVATE plat::base)

# App 固件按需链接所需模块：
target_link_libraries(app_elf PRIVATE plat::base)
```

### 方式 B：存量脚本构建项目接入（如现有 `build.ps1` / `build-ota.ps1`）
仅需追加两条头文件搜索路径并编译所需 `.c`/`.cpp`：
- `-I<root>/sdk/platform/include`
- `-I<root>/sdk/components/include`

---

## 4. Submodule 协作铁律（给 10 人团队）

1. 板卡主仓只允许锁 SDK 的稳定分支或 Release Tag（如 `v0.1.0`），不锁个人临时分支；
2. 改 SDK 代码必须遵守 **“先 SDK 仓切分支 → 跑通 `ctest` → 合入 `main`/打 Tag → 再更新板卡主仓指针”**；
3. 严禁在板卡主仓提交带脏改动（`modified content`）的 `sdk/` 指针。
