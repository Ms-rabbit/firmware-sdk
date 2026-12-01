/*!
    \file       boot_record.h
    \brief      跨板卡 OTA 试运行状态机与双副本持久化契约 (纯 C11)
    \details    1. 状态机路径：REQUESTED -> TRIAL (1..max_attempts) -> CONFIRMED / ROLLED_BACK；
                2. 零硬编码 Flash 地址：由板卡层通过 BootRecord_Store_t 注入 StorageHwOps_t 与扇区几何；
                3. 固定 44 字节线格式 (BOOT_RECORD_WIRE_SIZE)，彻底规避 -fshort-enums 下的 sizeof 漂移；
                4. 磁盘二进制布局与既有 Bootloader / App 双副本记录 100% 兼容。
*/
#ifndef SDK_OTA_BOOT_RECORD_H
#define SDK_OTA_BOOT_RECORD_H

#include "plat/storage/storage_block.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BOOT_RECORD_MAGIC_DEFAULT  UINT32_C(0x31435242)         /*!< "BRC1" */
#define BOOT_RECORD_COMMIT_DEFAULT UINT64_C(0x314352424F4B4159) /*!< "1BRCOKAY" */
#define BOOT_RECORD_WIRE_SIZE      (44U)                        /*!< 固定序列化长度: 3*u32 + sha256[32] */
#define BOOT_RECORD_MAX_ATTEMPTS   (3U)                         /*!< 默认最大试跑次数 */

typedef enum {
    BOOT_RECORD_STATE_INVALID = 0,
    BOOT_RECORD_STATE_REQUESTED,  /*!< 新镜像下载完成，请求试跑 */
    BOOT_RECORD_STATE_TRIAL,      /*!< 处于试运行启动阶段 */
    BOOT_RECORD_STATE_CONFIRMED,  /*!< 已确认稳定运行 (正式固件) */
    BOOT_RECORD_STATE_ROLLED_BACK /*!< 试跑超限或故障，判定回滚 */
} BootRecord_State_t;

typedef struct {
    BootRecord_State_t state;
    uint32_t           attempt_count;
    uint32_t           image_length;
    uint8_t            sha256[32];
} BootRecord_t;

/*! \brief 外部注入的 BootRecord 存储与策略句柄（零全局硬编码地址） */
typedef struct {
    StorageBlock_Config_t block_cfg;    /*!< 底层双副本 StorageBlock 配置 (payload_size 自动强制为 44B) */
    uint32_t              max_attempts; /*!< 最大试跑次数 (0 表示使用默认 BOOT_RECORD_MAX_ATTEMPTS) */
} BootRecord_Store_t;

/*! \brief 使用默认魔数与 44B 固定载荷构造 BootRecord_Store_t */
static inline BootRecord_Store_t BootRecord_MakeStore(const StorageHwOps_t *hw_ops,
                                                      void                 *hw_ctx,
                                                      uint32_t              base_addr,
                                                      uint32_t              block_size)
{
    BootRecord_Store_t store;
    store.block_cfg.hw_ops       = hw_ops;
    store.block_cfg.hw_ctx       = hw_ctx;
    store.block_cfg.base_addr    = base_addr;
    store.block_cfg.block_size   = block_size;
    store.block_cfg.magic        = BOOT_RECORD_MAGIC_DEFAULT;
    store.block_cfg.commit_token = BOOT_RECORD_COMMIT_DEFAULT;
    store.block_cfg.payload_size = (uint16_t)BOOT_RECORD_WIRE_SIZE;
    store.max_attempts           = BOOT_RECORD_MAX_ATTEMPTS;
    return store;
}

/*! \brief 读取当前最新的启动记录 */
bool BootRecord_Read(const BootRecord_Store_t *p_store, BootRecord_t *p_out_record);

/*! \brief 向对侧扇区两阶段持久化写入启动记录 */
bool BootRecord_Write(const BootRecord_Store_t *p_store, const BootRecord_t *p_in_record);

/*! \brief Bootloader 启动仲裁：推进试运行状态机并裁定本次是否允许引导 App */
bool BootRecord_AdvanceTrial(const BootRecord_Store_t *p_store,
                             BootRecord_t             *p_out_record,
                             bool                     *p_out_allow_boot);

/*! \brief App 稳定运行后调用：将 TRIAL 晋升为 CONFIRMED（已 CONFIRMED 时幂等返回 true） */
bool BootRecord_Confirm(const BootRecord_Store_t *p_store);

#ifdef __cplusplus
}
#endif

#endif /* SDK_OTA_BOOT_RECORD_H */
