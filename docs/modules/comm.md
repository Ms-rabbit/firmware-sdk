# 模块说明书：`plat::comm`（协议无关表驱动通信核心）

- **CMake Target**：`plat::comm`（C++17 静态库，依赖 `plat::can_bus` + `plat::base`）
- **头文件目录**：`platform/include/plat/comm/`
- **边界铁律**：零具体业务协议头文件依赖（不认识 CAN 协议号、电机、传感器），任何基于帧的通信产品均可直接复用。

---

## 1. 核心类与协作关系

```mermaid
flowchart LR
    HW["板级 CanHwOps_t (.rodata)"] --> CB["CanBus_t (plat::can_bus, C11)"]
    CB --> TP["plat::comm::CanFdTransport<br/>(CanTxPolicy[] + DLC映射)"]
    TP <--> HUB["plat::comm::CommHub<br/>(RxRoute[] + TxSlot[] + mode_mask)"]
    HUB --> RX["业务 IRxHandler"]
    TX["业务 ITxChannel"] --> HUB
    LEASE["plat::comm::SessionLease"] -. 租约与代次状态 .-> HUB
```

| 组件 | 头文件 | 核心职责 |
| :--- | :--- | :--- |
| **`CommHub`** | `plat/comm/comm_hub.hpp` | 接收按 `RxRoute[]` 掩码 + 模式门禁分发；发送按 `TxSlot[]` 优先级、空闲槽位水位线与单拍突发上限调度 |
| **`CanFdTransport`** | `plat/comm/can_fd_transport.hpp` | 桥接 `CommHub` 与 `CanBus`，查 `CanTxPolicy[]` 配置超时/可取消标记并回执 `ITxChannel::onTxDone(bool)` |
| **`SessionLease`** | `plat/comm/session_lease.hpp` | 纯 4 字段连接租约与维护配置窗口状态机，状态变更递增 `generation()` 供通道同步重置 |
| **`PhasedGrid` / `FaultEdgeTracker` / `HeartbeatScheduler`** | `plat/comm/telemetry_schedulers.hpp` | 纯算法、零协议依赖的 1/N 错相周期网格、故障位图边沿限频器与周期心跳节拍器 |

---

## 2. 推荐用法（0 字节 RAM 静态路由表）

板卡装配层（如 `CommTask.cpp`）只需在 Flash `.rodata` 中定义三张 `const` 表注入 `CanFdTransport` 与 `CommHub`：
- `constexpr CanTxPolicy kPolicies[]`：区分可靠事务（不可取消）与高频周期流（会话切换可中止）；
- `const RxRoute kRxRoutes[]`：按帧 ID 掩码与当前运行模式门禁分拣；
- `const TxSlot kTxSlots[]`：按数组顺序表达严格发送优先级。
