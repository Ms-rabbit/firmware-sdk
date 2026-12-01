# 模块说明书：`sdk::tactile`（多维度电子皮肤 / 行列扫描压力矩阵驱动）

- **CMake Target**：`sdk::tactile`（C++17 静态库，`-fno-exceptions -fno-rtti`，`PUBLIC` 依赖 `plat::sync`）
- **硬件契约**：纯 C11 [eskin_hw.h](../../components/include/sdk/tactile/eskin_hw.h)（`ESkinHwOps_t + void *ctx`）
- **核心类**：[eskin_matrix.hpp](../../components/include/sdk/tactile/eskin_matrix.hpp)（`ITactileArray`、`ESkinMatrixBase`、`ESkinMatrix<kRows, kCols>`）

---

## 一、设计亮点与契约边界

1. **零芯片耦合、零 PCB 硬编码**：
   - SDK 只操作规范的逻辑坐标 `row ∈ [0, rows-1]`、`col ∈ [0, cols-1]`；
   - 各板卡 PCB 专属的 MUX 跳线映射（如 `{2, 1, 0, 3, 4, 6}`）、开漏列引脚（`AG1..AG6`）以及中断向量（如 `ADC3_IRQHandler`）全部归属 Layer 3 板级 BSP；
   - 单板可按实际阵列维度实例化任意多片，例如手指 `ESkinMatrix<6, 6>` + 掌心 `ESkinMatrix<8, 8>`，共用同一份非模板代码体（零代码膨胀、零库内全局实例）。
2. **高精度一阶 IIR 低通滤波**：
   - 内部以 `float` 维持各点滤波状态（Cortex-M33 硬浮点单周期运算），首帧直通实测值初始化，避免上电从 0 爬升拖尾；输出四舍五入彻底消除整型向下截断导致的稳态死区。
3. **Ping-Pong 双缓冲零撕裂快照**：
   - ISR 写入后台缓冲，整帧扫描完毕后原子翻页并递增 `frame_seq`、记录 `timestamp_ms`，随后提前切通下一帧 `(0, 0)` 引脚（最大化模拟建立时间）再触发可选 `FrameReadyCallback`；
   - 任务层调用 `readFrame()` / `readRawFrame()` / `readNetFrame()` 时无锁校验拷贝前后 `frame_seq` 一致性（极端抢占下退避至短临界区兜底），保证整帧严格来自同一扫描周期。
4. **与 `sdk::finger_protocol`（`FP_TACTILE_BLOCK`）天然衔接**：
   - 整帧输出为行优先一维数组 `index = row * cols + col`，`TactileFrameMeta::frame_seq` 可直接映射到 `fp_tactile_block_t::frame_index`，按每包最多 `FP_TACTILE_MAX_SAMPLES (20)` 点切片发送。

---

## 二、板级接线示例（GD32 `TIMER5 + ADC3` 注入中断）

```cpp
// Layer 3 BSP: 板级实例上下文（零全局单例假设）
struct BoardESkinCtx {
    uint8_t row_map[6]; /* 例如单指板 PCB 映射: {2, 1, 0, 3, 4, 6} */
    /* GPIO 端口/引脚表... */
};

static void bspSelectRow(void* ctx, uint8_t row) {
    const auto* hw = static_cast<const BoardESkinCtx*>(ctx);
    const uint8_t ch = hw->row_map[row];
    /* 写 MUX_S0 / MUX_S1 / MUX_S2 */
}

static void bspSelectCol(void* ctx, uint8_t col) {
    /* 先释放所有列为高阻，再将 col 拉低 */
}

static constexpr ESkinHwOps_t kBoardESkinOps = {
    nullptr,        /* init 已在板级 BspInit 完成 */
    bspSelectRow,
    bspSelectCol,
    nullptr,
};

static BoardESkinCtx                     g_eskin_hw{{2, 1, 0, 3, 4, 6}};
static sdk::tactile::ESkinMatrix<6U, 6U> g_eskin{kBoardESkinOps, &g_eskin_hw};

// ADC3 注入转换完成中断（仅 3 行胶水代码）
extern "C" void ADC3_IRQHandler(void) {
    if (adc_interrupt_flag_get(ADC3, ADC_INT_FLAG_EOIC)) {
        adc_interrupt_flag_clear(ADC3, ADC_INT_FLAG_EOIC);
        const uint16_t raw = static_cast<uint16_t>(adc_inserted_data_read(ADC3, ADC_INSERTED_CHANNEL_0));
        g_eskin.onSampleISR(raw, boardMillisFromISR());
    }
}

// 任务层零撕裂读取完整 36 点
void tactileTaskTick() {
    uint16_t                       frame[36]{};
    sdk::tactile::TactileFrameMeta meta{};
    if (g_eskin.readFrame(frame, 36U, &meta)) {
        /* 打包 FP_TACTILE_BLOCK 上报或供抓取力控制使用 */
    }
}
```
