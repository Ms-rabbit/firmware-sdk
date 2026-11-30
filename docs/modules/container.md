# 模块说明书：`plat::container`（零堆静态数据结构）

- **CMake Target**：`plat::container`（Header-Only `INTERFACE` 库）
- **头文件目录**：`platform/include/plat/container/`
- **语言要求**：C++17（兼容 `-fno-exceptions -fno-rtti`）
- **外部依赖**：无（**零同步依赖、零中断依赖**）

---

## 1. 模块职责与边界

`plat::container` 提供编译期固定容量、零动态内存分配的基础容器，仅负责内存组织与时间复杂度可预测的存取语义：
- 队列本身**不自带锁**，单任务内部可零开销直接使用；
- 若需跨任务或跨 ISR 共享，由调用方显式配合 `plat::sync::CriticalGuard` 保护。

---

## 2. API 速查：`plat/container/static_ring_queue.hpp`

`template <typename T, std::size_t Capacity> class StaticRingQueue final`（`Capacity > 0`）

| 方法 | 复杂度 | 说明 |
| :--- | :---: | :--- |
| `bool push(const T& item) noexcept` | $O(1)$ | 队尾入队；队列满时返回 `false`，不覆盖旧元素 |
| `bool peek(T& out_item) const noexcept` | $O(1)$ | 只读查看队头元素不出队；空队返回 `false` |
| `bool pop(T& out_item) noexcept` | $O(1)$ | 队头出队；空队返回 `false` |
| `void clear() noexcept` | $O(1)$ | 清空计数与读写游标 |
| `empty()` / `full()` / `size()` / `capacity()` | $O(1)$ | 队列状态与容量查询 |

---

## 3. 使用示例

```cpp
#include "plat/container/static_ring_queue.hpp"

plat::container::StaticRingQueue<uint32_t, 8U> queue{};
queue.push(42U);

uint32_t head = 0U;
if (queue.peek(head) && queue.pop(head))
{
    /* head == 42U */
}
```
