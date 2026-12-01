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

## 二、一键运行 PC 单元测试（CMake + GoogleTest）

仓库自带离线 `third_party/googletest`（仅在 `SDK_BUILD_TESTS=ON` 时参与 PC 宿主机编译，对 MCU 交叉编译零影响）：

```powershell
cmake --preset host-mingw
cmake --build --preset host-mingw
ctest --preset host-mingw --verbose
```

## 三、模块迁入进度

| 层级 | 模块 | CMake Target | 状态 | 文档 |
| :--- | :--- | :--- | :---: | :--- |
| Layer 1 (`platform`) | `base`（端序 / CRC32 / SHA256 / 回绕时间） | `plat::base` | ✅ 已落地 | [docs/modules/base.md](docs/modules/base.md) |
| Layer 1 (`platform`) | `sync`（临界区 / SeqLock / SnapshotSlot） | `plat::sync` | ✅ 已落地 | [docs/modules/sync.md](docs/modules/sync.md) |
| Layer 1 (`platform`) | `container`（零堆静态环形队列） | `plat::container` | ✅ 已落地 | [docs/modules/container.md](docs/modules/container.md) |
| Layer 1 (`platform`) | `storage`（双扇区块存储 / 循环日志） | `plat::storage` | ✅ 已落地 | [docs/modules/storage.md](docs/modules/storage.md) |
| Layer 1 (`platform`) | `bus`（纯 C11 `can_bus` / 零 RTOS 依赖 `uart_bus`） | `plat::bus` (`plat::can_bus` / `plat::uart_bus`) | ✅ 已落地 | [docs/modules/bus.md](docs/modules/bus.md) |
| Layer 1 (`platform`) | `comm`（`CommHub` / `CanFdTransport` / `SessionLease`） | `plat::comm` | ✅ 已落地 | [docs/modules/comm.md](docs/modules/comm.md) |
| Layer 2 (`components`) | `protocol` / `drivers` / `motion` / `storage_svc` | `sdk::*` | ⏳ 待迁入 | — |

## 四、团队文档导航

- [架构边界与板卡接入指南](docs/architecture.md)
- [统一命名与嵌入式编码规范](docs/coding_standards.md)
- [base 模块说明书](docs/modules/base.md)
- [sync 模块说明书](docs/modules/sync.md)
- [container 模块说明书](docs/modules/container.md)
- [storage 模块说明书](docs/modules/storage.md)
- [bus 模块说明书](docs/modules/bus.md)
- [comm 模块说明书](docs/modules/comm.md)
