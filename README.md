# Firmware SDK

面向多板卡（单指板、双自由度指板、掌板、纯触觉板等）的嵌入式统一软件底座与产品线共享组件库。

## 一、核心分层

```mermaid
flowchart TD
    L3["Layer 3: 各板卡应用仓 (board/ + app/)<br/>BSP引脚、Boot移植、BoardTopology、SystemBoot/CommTask接线"]
    L2["Layer 2: components/ (命名空间 sdk::, 头文件 sdk/...)<br/>产品线共享协议、器件驱动、运动控制与通用服务"]
    L1["Layer 1: platform/ (命名空间 plat::, 头文件 plat/...)<br/>跨项目纯机制底座：零产品协议、零芯片寄存器、零RTOS强依赖"]

    L3 --> L2
    L3 --> L1
    L2 --> L1
```

- **单向依赖红线**：`platform/` 编译时仅可见 `platform/include`，物理上禁止反向引用 `components/`。
- **硬件无关红线**：全仓禁止 `#include` 芯片寄存器（如 `gd32*.h` / `stm32*.h`）或板级 BSP 头文件，硬件能力统一经 `*_hw.h` 函数表或纯虚接口注入。

## 二、一键构建与验证（PC 单测 / 端到端示例 / ARM 交叉编译）

### 1. PC 宿主机单测与端到端示例（MinGW GCC + GoogleTest）

仓库自带离线 `third_party/googletest`（仅在非交叉编译且 `SDK_BUILD_TESTS=ON` 时参与 PC 编译，对 MCU 交叉编译零影响）：

```powershell
cmake --preset host-mingw
cmake --build --preset host-mingw
ctest --preset host-mingw --output-on-failure
```

### 2. ARM Cortex-M33 静态库一键交叉编译（`arm-none-eabi-gcc/g++`, FPv5-SP-D16 hard）

使用内置工具链 [cmake/arm-cortex-m33.cmake](cmake/arm-cortex-m33.cmake)（若 `arm-none-eabi-gcc` 不在 `PATH` 中，只需设置环境变量 `ARM_TOOLCHAIN_BIN` 指向其 `bin` 目录）：

```powershell
$env:ARM_TOOLCHAIN_BIN = "D:\path\to\arm-gnu-toolchain\bin"
cmake --preset arm-cortex-m33
cmake --build --preset arm-cortex-m33
```

### 3. 板卡端到端接入示例

- [examples/dual_axis_finger_board/main.cpp](examples/dual_axis_finger_board/main.cpp)：零全局实例、零堆、零异常的双轴灵巧手板卡完整闭环示范，同时作为 CTest 用例 `example.dual_axis_finger_board` 自动验证全链路咬合（`CAN-FD` → `CommHub` + `SessionLease` → `finger_protocol` → `JointActuator` 双编码器 `Ma600` + 纯电机轴 `GaiaMotorDriver` + `StrainBridge<2>` → `SeqLock` → 遥测回包）。

## 三、模块迁入进度

| 层级 | 模块 | CMake Target | 状态 | 文档 |
| :--- | :--- | :--- | :---: | :--- |
| Layer 1 (`platform`) | `base`（端序 / CRC32 / SHA256 / 回绕时间） | `plat::base` | ✅ 已落地 | [docs/modules/base.md](docs/modules/base.md) |
| Layer 1 (`platform`) | `sync`（临界区 / SeqLock / SnapshotSlot） | `plat::sync` | ✅ 已落地 | [docs/modules/sync.md](docs/modules/sync.md) |
| Layer 1 (`platform`) | `container`（零堆静态环形队列） | `plat::container` | ✅ 已落地 | [docs/modules/container.md](docs/modules/container.md) |
| Layer 1 (`platform`) | `storage`（双扇区块存储 / 循环日志） | `plat::storage` | ✅ 已落地 | [docs/modules/storage.md](docs/modules/storage.md) |
| Layer 1 (`platform`) | `bus`（纯 C11 `can_bus` / 零 RTOS 依赖 `uart_bus`） | `plat::bus` (`plat::can_bus` / `plat::uart_bus`) | ✅ 已落地 | [docs/modules/bus.md](docs/modules/bus.md) |
| Layer 1 (`platform`) | `comm`（`CommHub` / `CanFdTransport` / `SessionLease`） | `plat::comm` | ✅ 已落地 | [docs/modules/comm.md](docs/modules/comm.md) |
| Layer 2 (`components`) | `ota`（纯 C11 `ota_protocol` / `boot_record` 试跑状态机） | `sdk::ota` (`sdk::ota_protocol` / `sdk::boot_record`) | ✅ 已落地 | [docs/modules/ota.md](docs/modules/ota.md) |
| Layer 2 (`components`) | `protocol`（纯 C11 灵巧手 CAN-FD V2.0 业务协议栈） | `sdk::finger_protocol` | ✅ 已落地 | [docs/modules/protocol.md](docs/modules/protocol.md) |
| Layer 2 (`components`) | `encoder`（`IEncoder` + 多实例 `Ma600`） | `sdk::encoder` | ✅ 已落地 | [docs/modules/encoder.md](docs/modules/encoder.md) |
| Layer 2 (`components`) | `strain`（多通道 `StrainBridge` + 1D 标量卡尔曼） | `sdk::strain` | ✅ 已落地 | [docs/modules/strain.md](docs/modules/strain.md) |
| Layer 2 (`components`) | `motor`（`IMotorDriver` + 多实例 `GaiaMotorDriver`） | `sdk::motor` | ✅ 已落地 | [docs/modules/motor.md](docs/modules/motor.md) |
| Layer 2 (`components`) | `motion`（`Joint` / `JointController` / `JointActuator`） | `sdk::motion` | ✅ 已落地 | [docs/modules/motion.md](docs/modules/motion.md) |
| Layer 2 (`components`) | `tactile`（多维度电子皮肤 `ESkinMatrix<R, C>` 双缓冲驱动） | `sdk::tactile` | ✅ 已落地 | [docs/modules/tactile.md](docs/modules/tactile.md) |

## 四、团队文档导航

- [架构边界与板卡接入指南](docs/architecture.md)
- [统一命名与嵌入式编码规范](docs/coding_standards.md)
- [base 模块说明书](docs/modules/base.md)
- [sync 模块说明书](docs/modules/sync.md)
- [container 模块说明书](docs/modules/container.md)
- [storage 模块说明书](docs/modules/storage.md)
- [bus 模块说明书](docs/modules/bus.md)
- [comm 模块说明书](docs/modules/comm.md)
- [ota 模块说明书](docs/modules/ota.md)
- [protocol 模块说明书](docs/modules/protocol.md)
- [encoder 模块说明书](docs/modules/encoder.md)
- [strain 模块说明书](docs/modules/strain.md)
- [motor 模块说明书](docs/modules/motor.md)
- [motion 模块说明书](docs/modules/motion.md)
- [tactile 模块说明书](docs/modules/tactile.md)
