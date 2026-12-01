/*!
    \file       storage_journal.h
    \brief      通用扇区环形追加单调计数日志引擎接口 (C11 / C++17 通用)
    \details    1. 扇区内按 32 字节槽位顺序追加，最大化 Flash 擦写寿命；
                2. 每条记录包含双份计数、CRC-32 与 64-bit Commit Marker，抗断电半写残损；
                3. 扇区写满后自动安全擦除并从 Slot 0 轮转继续递增；
                4. 磁盘二进制布局与既有 GD32 启动日志产线脚本完全兼容。
*/
#ifndef PLAT_STORAGE_STORAGE_JOURNAL_H
#define PLAT_STORAGE_STORAGE_JOURNAL_H

#include "plat/storage/storage_hw.h"

#ifdef __cplusplus
extern "C" {
#endif

#define STORAGE_JOURNAL_RECORD_SIZE    (32U)
#define STORAGE_JOURNAL_MAGIC_DEFAULT  UINT32_C(0x314A4342)         /* "1JCB" */
#define STORAGE_JOURNAL_COMMIT_DEFAULT UINT64_C(0x434F4D4D49543131) /* "COMMIT11" */

/*! \brief 日志操作结果码 */
typedef enum {
    STORAGE_JOURNAL_OK = 0,        /*!< 操作成功 */
    STORAGE_JOURNAL_UNINITIALIZED, /*!< 扇区全为空白擦除态 (尚未格式化) */
    STORAGE_JOURNAL_CORRUPT,       /*!< 扇区内容校验失败、跳号或含非法脏数据 */
    STORAGE_JOURNAL_IO,            /*!< 底层 Flash 读/写/擦除 IO 错误 */
    STORAGE_JOURNAL_EXHAUSTED,     /*!< 计数器已达 UINT32_MAX 上限 */
    STORAGE_JOURNAL_INVALID        /*!< 非法配置或空指针参数 */
} StorageJournal_Result_t;

/*! \brief 环形追加日志几何与硬件注入配置 */
typedef struct {
    const StorageHwOps_t *hw_ops;        /*!< 底层 Flash 操作表 (必填) */
    void                 *hw_ctx;        /*!< 透传给 hw_ops 的实例上下文 (可为 NULL) */
    uint32_t              base_addr;     /*!< 日志扇区起始物理地址 */
    uint32_t              total_size;    /*!< 日志区总字节数 (须为 32 的正整数倍，例如 2048) */
    uint32_t              magic;         /*!< 日志魔数 */
    uint64_t              commit_marker; /*!< 64-bit 提交标记 */
} StorageJournal_Config_t;

/*!
    \brief      只读扫描并获取当前最新的单调计数值
    \param[in]  p_cfg: 日志配置与硬件操作表
    \param[out] p_out_count: 输出当前最新计数值
    \return     StorageJournal_Result_t
*/
StorageJournal_Result_t StorageJournal_ReadCurrent(const StorageJournal_Config_t *p_cfg,
                                                   uint32_t *p_out_count);

/*!
    \brief      顺序追加递增计数记录（扇区满时自动擦除轮转至 Slot 0）
    \param[in]  p_cfg: 日志配置与硬件操作表
    \param[out] p_out_new_count: 写入成功后的新计数值
    \return     StorageJournal_Result_t
*/
StorageJournal_Result_t StorageJournal_Advance(const StorageJournal_Config_t *p_cfg,
                                               uint32_t *p_out_new_count);

/*!
    \brief      显式擦除格式化日志扇区并写入初始锚点记录 (count = 0)
    \param[in]  p_cfg: 日志配置与硬件操作表
    \return     StorageJournal_Result_t
*/
StorageJournal_Result_t StorageJournal_Format(const StorageJournal_Config_t *p_cfg);

#ifdef __cplusplus
}
#endif

#endif /* PLAT_STORAGE_STORAGE_JOURNAL_H */
