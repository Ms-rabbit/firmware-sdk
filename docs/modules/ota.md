# 模块说明书：`sdk::ota`（OTA 协议与试跑状态机）

- **CMake Targets**：
  - `sdk::ota_protocol`（纯 C11 静态库，仅依赖 `plat::base`，Bootloader / App / 上位机共用）
  - `sdk::boot_record`（纯 C11 静态库，依赖 `plat::storage` + `plat::base`，Bootloader / App 共用）
  - `sdk::ota`（聚合 `INTERFACE` 库，按需同时引入上述两者）
- **头文件目录**：`components/include/sdk/ota/`

---

## 1. 模块组成

| 组件 | 头文件 | 职责 |
| :--- | :--- | :--- |
| **`ota_protocol`** | `sdk/ota/ota_protocol.h` | OTA CAN ID 生成/匹配、Enter Request/Reply、Info Request/Response 编解码与严格格式校验 |
| **`boot_record`** | `sdk/ota/boot_record.h` | 跨板卡 OTA 试运行状态机（`REQUESTED → TRIAL(1..N) → CONFIRMED / ROLLED_BACK`），基于 `plat::storage` 双副本 Ping-Pong 持久化 |

---

## 2. 硬件与分区地址解耦约定

`sdk::boot_record` 不包含任何具体芯片的 Flash 地址常量或产线 GDB 断点符号。板卡接入时只需用 1 行构造 `BootRecord_Store_t` 注入 Flash 操作表与分区几何即可：

```c
const BootRecord_Store_t store = BootRecord_MakeStore(
    &g_flash_hw_ops, &g_flash_ctx, BOARD_BOOT_RECORD_ADDR, BOARD_FLASH_SECTOR_SIZE);

BootRecord_t rec;
bool allow_boot = false;
if (BootRecord_AdvanceTrial(&store, &rec, &allow_boot) && allow_boot) {
    /* 引导 App */
}
```

- 持久化载荷固定为 `BOOT_RECORD_WIRE_SIZE`（44 字节 = 3 × `uint32_t` + `sha256[32]`），完全不受编译器 `-fshort-enums` 影响，与既有双副本磁盘格式 100% 二进制兼容。

---

## 3. 线协议兼容提醒

> [!WARNING]
> 当前既有线协议 `ota_can_id_req()` / `ota_can_id_resp()` 对 `node` 保留 4-bit 掩码（`& 0x0FU`，节点范围 `1..15`），而 `sdk::finger_protocol` 支持 7-bit 节点（`1..126`）。若后续产线需要超过 15 个 OTA 节点，必须与上位机 OTA 烧录脚本同步放宽掩码。
