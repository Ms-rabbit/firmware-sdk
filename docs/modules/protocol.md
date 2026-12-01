# 模块说明书：`sdk::finger_protocol`（灵巧手 CAN-FD V2.0 业务协议栈）

- **CMake Target**：`sdk::finger_protocol`（纯 C11 静态库，仅依赖 `plat::base`）
- **头文件**：`components/include/sdk/protocol/finger_protocol.h`
- **定位**：纯无状态编解码与静态线格式合规校验库；不依赖 `plat::bus`、不依赖任何 MCU/RTOS 头文件，可直接用于 App 固件与 PC 上位机/测试工具。

---

## 1. 提供的核心能力

| API | 作用 |
| :--- | :--- |
| `fp_id_encode()` / `fp_id_decode()` | 29 位扩展 CAN-ID（`priority / class_id / source / destination / topic`）双向转换 |
| `fp_dlc_to_len()` / `fp_len_to_dlc()` | CAN-FD DLC（0..15）与合法数据长度（0..8, 12, 16, 20, 24, 32, 48, 64）双向映射 |
| `fp_validate_frame()` | 静态包络门禁（物理链路标志、路由方向/地址、优先级、版本、flags、长度）+ 20 种载荷深层合规校验 |
| `fp_encode()` | 将 `fp_message_t` 编码为 `fp_frame_t`，执行发送前路由/flags/载荷自检（失败不污染输出） |
| `fp_decode()` | 校验并解包 `fp_frame_t` 到 `fp_message_t`（失败时保证不改动 `*message`） |

---

## 2. 边界与注意事项

- **仅负责静态线协议合法性**：`fp_decode()` 返回 `FP_OK` 仅代表字节布局、枚举范围、未用位清零与 float 非 NaN/Inf 合规；会话租约、状态机权限、通道存在性仍由应用层裁决。
- **零重复端序实现**：内部全部复用 `plat/base/byte_order.h`；已清理历史未使用的 `fp_port_t / fp_send / fp_receive`，发送调度统一交由 `plat::comm`（`CommHub` + `CanFdTransport`）完成。
