/*!
    \file       usb_hid_bus.c
    \brief      通用无 OS 依赖 USB CustomHID 逻辑总线中间件实现 (C11，Acquire/Release 并发安全)
*/
#include "plat/bus/usb_hid_bus.h"

#include <string.h>

/*! \brief 计算环形队列下一个槽位索引 */
static size_t usbhid_nextSlot(size_t idx, size_t slot_count) {
    return (idx + 1U) % slot_count;
}

/*! \brief 校验配置与调用方静态缓冲，初始化 USB CustomHID 逻辑总线 */
Status_t UsbHidBus_Init(UsbHidBus_t *p_bus, const UsbHidBus_Config_t *p_cfg) {
    if ((p_bus == NULL) || (p_cfg == NULL) || !UsbHidHw_IsValid(p_cfg->hw_ops) ||
        (p_cfg->report_size == 0U) || (p_cfg->rx_storage_buf == NULL) ||
        (p_cfg->rx_meta_buf == NULL) || (p_cfg->rx_slot_count < 2U)) {
        return STATUS_ERR_PARAM;
    }

    memset(p_bus, 0, sizeof(*p_bus));
    p_bus->config = *p_cfg;
    __atomic_store_n(&p_bus->rx_head, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&p_bus->rx_tail, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&p_bus->is_started, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&p_bus->is_initialized, 1U, __ATOMIC_RELEASE);
    return STATUS_OK;
}

/*! \brief 安全启停门控后清零游标并以 Release 屏障启动收发 */
Status_t UsbHidBus_Start(UsbHidBus_t *p_bus) {
    if ((p_bus == NULL) || (__atomic_load_n(&p_bus->is_initialized, __ATOMIC_ACQUIRE) == 0U)) {
        return STATUS_ERR_PARAM;
    }

    /* 先停用 ISR 入口，再复位游标，最后以 Release 屏障重新开放，消除与中断的竞态 */
    __atomic_store_n(&p_bus->is_started, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&p_bus->rx_head, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&p_bus->rx_tail, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&p_bus->is_started, 1U, __ATOMIC_RELEASE);
    return STATUS_OK;
}

/*! \brief 停止总线，阻止后续发送并忽略新到达的 ISR 报文 */
Status_t UsbHidBus_Stop(UsbHidBus_t *p_bus) {
    if ((p_bus == NULL) || (__atomic_load_n(&p_bus->is_initialized, __ATOMIC_ACQUIRE) == 0U)) {
        return STATUS_ERR_PARAM;
    }
    __atomic_store_n(&p_bus->is_started, 0U, __ATOMIC_RELEASE);
    return STATUS_OK;
}

/*! \brief 原子查询总线是否已完成初始化 */
bool UsbHidBus_IsInitialized(const UsbHidBus_t *p_bus) {
    return (p_bus != NULL) && (__atomic_load_n(&p_bus->is_initialized, __ATOMIC_ACQUIRE) != 0U);
}

/*! \brief 原子查询总线是否已初始化且处于运行就绪态 */
bool UsbHidBus_IsReady(const UsbHidBus_t *p_bus) {
    return (p_bus != NULL) && (__atomic_load_n(&p_bus->is_initialized, __ATOMIC_ACQUIRE) != 0U) &&
           (__atomic_load_n(&p_bus->is_started, __ATOMIC_ACQUIRE) != 0U);
}

/*! \brief 非阻塞发送一包 HID Report 并原子更新发送/忙/错误统计 */
Status_t UsbHidBus_Transmit(UsbHidBus_t *p_bus, const uint8_t *p_data, uint16_t len) {
    if ((p_bus == NULL) || (p_data == NULL) || (len == 0U) || !UsbHidBus_IsReady(p_bus) ||
        (len > p_bus->config.report_size)) {
        return STATUS_ERR_PARAM;
    }

    if ((p_bus->config.hw_ops->is_tx_ready != NULL) &&
        !p_bus->config.hw_ops->is_tx_ready(p_bus->config.hw_ctx)) {
        __atomic_fetch_add(&p_bus->stats.tx_busy_rejected, 1U, __ATOMIC_RELAXED);
        return STATUS_ERR_BUSY;
    }

    if (!p_bus->config.hw_ops->send_report(p_bus->config.hw_ctx, p_data, len)) {
        __atomic_fetch_add(&p_bus->stats.tx_hw_errors, 1U, __ATOMIC_RELAXED);
        return STATUS_ERR_HARDWARE;
    }

    __atomic_fetch_add(&p_bus->stats.tx_reports_total, 1U, __ATOMIC_RELAXED);
    __atomic_fetch_add(&p_bus->stats.tx_bytes_total, (uint32_t)len, __ATOMIC_RELAXED);
    return STATUS_OK;
}

/*! \brief 消费者侧以 Acquire/Release 屏障从 SPSC 环形队列弹出一包 HID Report */
bool UsbHidBus_Receive(UsbHidBus_t *p_bus, uint8_t *p_out_data, uint16_t max_len,
                       uint16_t *p_out_len, uint32_t *p_out_timestamp_ms) {
    if ((p_bus == NULL) || (p_out_data == NULL) || (max_len == 0U) ||
        !UsbHidBus_IsInitialized(p_bus)) {
        return false;
    }

    const size_t tail = __atomic_load_n(&p_bus->rx_tail, __ATOMIC_RELAXED);
    const size_t head = __atomic_load_n(&p_bus->rx_head, __ATOMIC_ACQUIRE);
    if (tail == head) {
        return false;
    }

    const UsbHidBus_SlotMeta_t meta = p_bus->config.rx_meta_buf[tail];
    const uint16_t copy_len = (meta.len <= max_len) ? meta.len : max_len;
    const uint8_t *slot_ptr =
        p_bus->config.rx_storage_buf + (tail * (size_t)p_bus->config.report_size);
    memcpy(p_out_data, slot_ptr, copy_len);

    if (p_out_len != NULL) {
        *p_out_len = copy_len;
    }
    if (p_out_timestamp_ms != NULL) {
        *p_out_timestamp_ms = meta.timestamp_ms;
    }

    const size_t next_tail = usbhid_nextSlot(tail, p_bus->config.rx_slot_count);
    __atomic_store_n(&p_bus->rx_tail, next_tail, __ATOMIC_RELEASE);
    return true;
}

/*! \brief 原子计算当前接收环形队列中的待读报文数 */
size_t UsbHidBus_GetRxPendingCount(const UsbHidBus_t *p_bus) {
    if ((p_bus == NULL) || !UsbHidBus_IsInitialized(p_bus)) {
        return 0U;
    }
    const size_t cap = p_bus->config.rx_slot_count;
    const size_t head = __atomic_load_n(&p_bus->rx_head, __ATOMIC_ACQUIRE);
    const size_t tail = __atomic_load_n(&p_bus->rx_tail, __ATOMIC_ACQUIRE);
    return (head >= tail) ? (head - tail) : (cap - (tail - head));
}

/*! \brief 消费者侧清空接收队列中全部未读报文 */
void UsbHidBus_FlushRx(UsbHidBus_t *p_bus) {
    if ((p_bus == NULL) || !UsbHidBus_IsInitialized(p_bus)) {
        return;
    }
    const size_t head = __atomic_load_n(&p_bus->rx_head, __ATOMIC_ACQUIRE);
    __atomic_store_n(&p_bus->rx_tail, head, __ATOMIC_RELEASE);
}

/*! \brief 以 Release 屏障绑定或解绑 USB OUT 接收通知回调 */
void UsbHidBus_BindRxNotify(UsbHidBus_t *p_bus, UsbHidBus_RxNotifyCallback_t cb, void *user_ctx) {
    if ((p_bus == NULL) || !UsbHidBus_IsInitialized(p_bus)) {
        return;
    }
    __atomic_store_n(&p_bus->rx_cb_ctx, user_ctx, __ATOMIC_RELAXED);
    __atomic_store_n(&p_bus->rx_notify_cb, cb, __ATOMIC_RELEASE);
}

/*! \brief 原子读取总线收发/忙/溢出统计快照 */
void UsbHidBus_GetStats(const UsbHidBus_t *p_bus, UsbHidBus_Stats_t *p_out_stats) {
    if ((p_bus == NULL) || (p_out_stats == NULL) || !UsbHidBus_IsInitialized(p_bus)) {
        return;
    }
    p_out_stats->tx_reports_total =
        __atomic_load_n(&p_bus->stats.tx_reports_total, __ATOMIC_RELAXED);
    p_out_stats->tx_bytes_total = __atomic_load_n(&p_bus->stats.tx_bytes_total, __ATOMIC_RELAXED);
    p_out_stats->tx_busy_rejected =
        __atomic_load_n(&p_bus->stats.tx_busy_rejected, __ATOMIC_RELAXED);
    p_out_stats->tx_hw_errors = __atomic_load_n(&p_bus->stats.tx_hw_errors, __ATOMIC_RELAXED);
    p_out_stats->rx_reports_total =
        __atomic_load_n(&p_bus->stats.rx_reports_total, __ATOMIC_RELAXED);
    p_out_stats->rx_bytes_total = __atomic_load_n(&p_bus->stats.rx_bytes_total, __ATOMIC_RELAXED);
    p_out_stats->rx_overflow_dropped =
        __atomic_load_n(&p_bus->stats.rx_overflow_dropped, __ATOMIC_RELAXED);
}

/*! \brief 逐字段原子清零统计计数器，消除与 ISR 的数据竞争 */
void UsbHidBus_ResetStats(UsbHidBus_t *p_bus) {
    if ((p_bus == NULL) || !UsbHidBus_IsInitialized(p_bus)) {
        return;
    }
    __atomic_store_n(&p_bus->stats.tx_reports_total, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&p_bus->stats.tx_bytes_total, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&p_bus->stats.tx_busy_rejected, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&p_bus->stats.tx_hw_errors, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&p_bus->stats.rx_reports_total, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&p_bus->stats.rx_bytes_total, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&p_bus->stats.rx_overflow_dropped, 0U, __ATOMIC_RELAXED);
}

/*! \brief USB OUT 中断入口：拷贝报文入 SPSC 环形队列并触发可选通知回调 */
void UsbHidBus_OnRxReport_ISR(UsbHidBus_t *p_bus, const uint8_t *p_report, uint16_t len,
                              uint32_t now_ms) {
    if ((p_bus == NULL) || (p_report == NULL) || (len == 0U) ||
        (__atomic_load_n(&p_bus->is_initialized, __ATOMIC_ACQUIRE) == 0U) ||
        (__atomic_load_n(&p_bus->is_started, __ATOMIC_ACQUIRE) == 0U)) {
        return;
    }

    const uint16_t copy_len = (len <= p_bus->config.report_size) ? len : p_bus->config.report_size;

    const size_t head = __atomic_load_n(&p_bus->rx_head, __ATOMIC_RELAXED);
    const size_t next = usbhid_nextSlot(head, p_bus->config.rx_slot_count);
    const size_t tail = __atomic_load_n(&p_bus->rx_tail, __ATOMIC_ACQUIRE);

    if (next == tail) {
        __atomic_fetch_add(&p_bus->stats.rx_overflow_dropped, 1U, __ATOMIC_RELAXED);
    } else {
        uint8_t *slot_ptr =
            p_bus->config.rx_storage_buf + (head * (size_t)p_bus->config.report_size);
        memcpy(slot_ptr, p_report, copy_len);
        p_bus->config.rx_meta_buf[head].len = copy_len;
        p_bus->config.rx_meta_buf[head].timestamp_ms = now_ms;
        __atomic_store_n(&p_bus->rx_head, next, __ATOMIC_RELEASE);

        __atomic_fetch_add(&p_bus->stats.rx_reports_total, 1U, __ATOMIC_RELAXED);
        __atomic_fetch_add(&p_bus->stats.rx_bytes_total, (uint32_t)copy_len, __ATOMIC_RELAXED);
    }

    UsbHidBus_RxNotifyCallback_t cb = __atomic_load_n(&p_bus->rx_notify_cb, __ATOMIC_ACQUIRE);
    if (cb != NULL) {
        void *cb_ctx = __atomic_load_n(&p_bus->rx_cb_ctx, __ATOMIC_RELAXED);
        cb(cb_ctx, p_report, copy_len, now_ms);
    }
}
