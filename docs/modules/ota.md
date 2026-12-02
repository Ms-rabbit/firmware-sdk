# 模块说明书：`sdk::boot_record`（固件试运行状态机与双副本持久化）

- **CMake Target**：`sdk::boot_record`（纯 C11 静态库，依赖 `plat::storage` + `plat::base`，Bootloader / App 共用）
- **头文件**：`components/include/sdk/ota/boot_record.h`
- **边界说明**：本模块仅管理片上 Flash 的双副本试运行元数据，**不含任何上位机通信/OTA 线协议**（CAN-FD OTA 线协议由外部协议仓库 `finger-protocol` 的 `finger::ota_protocol` 独立提供）。

---

## 1. 状态机生命周期

`REQUESTED` → `TRIAL (attempt 1..N)` → `CONFIRMED`（App 自检通过后调用 `BootRecord_Confirm` 转正）或 `ROLLED_BACK`（连续试运行耗尽自动拒绝引导）。

## 2. 硬件与分区地址解耦约定

`sdk::boot_record` 不包含任何具体芯片的 Flash 地址常量。板卡接入时只需构造 `BootRecord_Store_t` 注入 Flash 操作表与分区几何即可：

```c
const BootRecord_Store_t store = BootRecord_MakeStore(
    &g_flash_hw_ops, &g_flash_ctx, BOARD_BOOT_RECORD_ADDR, BOARD_FLASH_SECTOR_SIZE);

BootRecord_t rec;
bool allow_boot = false;
if (BootRecord_AdvanceTrial(&store, &rec, &allow_boot) && allow_boot) {
    /* 校验镜像并引导 App */
}
```

- 持久化载荷固定为 `BOOT_RECORD_WIRE_SIZE`（44 字节 = 3 × `uint32_t` + `sha256[32]`），完全不受编译器 `-fshort-enums` 影响，与既有双副本磁盘格式 100% 二进制兼容。
