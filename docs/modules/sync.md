# 模块说明书：`plat::sync`（跨上下文同步与无锁快照原语）

- **CMake Target**：`plat::sync`（Header-Only `INTERFACE` 库）
- **头文件目录**：`platform/include/plat/sync/`
- **语言要求**：C++17（兼容 `-fno-exceptions -fno-rtti`）
- **外部依赖**：无（不依赖 RTOS、不依赖具体芯片外设）

---

## 1. 选型速查表（10 秒选对工具）

| 原语 | 适用场景 | 写者开销 | 读者开销 | 多写者 / ISR 写入 | 有效标志 |
| :--- | :--- | :--- | :--- | :---: | :---: |
| **`CriticalGuard`** | 极短定长状态修改或复合字段互斥（< 数微秒） | 关/复原 `PRIMASK` | — | 支持嵌套 | — |
| **`SeqLock<T>`** | **1kHz 高频状态快照黑板**（如电机/传感器快照），1 个任务持续写、多个任务随时读 | **零关中断**，纯原子序 + `memcpy` | 无锁自旋（极少数冲突退避临界区，WCET 有界） | **仅限单写者** | 无（默认全零初始态） |
| **`SnapshotSlot<T>`** | 低频配置或事件槽、ISR 写入、或**需要区分“是否已收到首帧有效数据”** | 短临界区整块拷贝 | 短临界区整块拷贝 | **支持多写者与 ISR** | **有（`isValid()`）** |

---

## 2. API 速查

### 2.1 `plat/sync/critical_guard.hpp`
- `plat::sync::CriticalGuard guard;`：构造时保存并关闭中断（Cortex-M `PRIMASK`），析构时自动恢复；支持多层嵌套。
- 宿主机单测辅助：`CriticalGuard::mockDepth()` / `CriticalGuard::resetMockDepth()`。

### 2.2 `plat/sync/seq_lock.hpp`（要求 `T` 为 `trivially_copyable`）
- `void reset() noexcept`：复位序列号与数据为默认值。
- `void publish(const T& value) noexcept`：单写者发布一致快照。
- `bool tryRead(T& out_value) const noexcept`：单次无锁尝试读取（无并发写入返回 `true`，冲突返回 `false`）。
- `void read(T& out_value) const noexcept`：最多无锁重试 `kMaxReadRetries (8)` 次，极端抢占下退避至短临界区兜底，保证必定返回一致快照。

### 2.3 `plat/sync/snapshot_slot.hpp`
- `void reset() noexcept`：清空数据并将有效位清零。
- `void publish(const T& value) noexcept`：原子发布数据并置有效。
- `bool read(T& out_value) const noexcept`：若已有效则拷出至 `out_value` 并返回 `true`；未发布返回 `false` 且不修改 `out_value`。
- `bool isValid() const noexcept`：查询是否持有有效快照。

---

## 3. 使用红线

1. **`CriticalGuard` 内禁止调用任何阻塞 API、浮点重运算或外设轮询**；
2. **`SeqLock<T>` 严禁两个任务/ISR 同时调用 `publish()`**（多写者场景请改用 `SnapshotSlot<T>`）；
3. 所有快照结构体必须静态定长，禁止在 `T` 中放裸指针或动态容器。
