/*!
    \file       storage_block.h
    \brief      通用双副本 Ping-Pong A/B 块存储引擎接口 (C11 / C++17 通用)
    \details    1. 双扇区 A/B 轮转写入，抗写入中途掉电与单扇区残损；
                2. 采用 CRC-32 全文校验 + 64-bit Commit Token 两阶段安全提交；
                3. 内置代次 (generation) 递增与等值写入去重，减少 Flash 擦写磨损；
                4. 磁盘二进制布局与既有 GD32 板级配置 / BootRecord 产线脚本完全兼容。
*/
#ifndef PLAT_STORAGE_STORAGE_BLOCK_H
#define PLAT_STORAGE_STORAGE_BLOCK_H

#include "plat/storage/storage_hw.h"

#ifdef __cplusplus
extern "C" {
#endif

#define STORAGE_BLOCK_MAGIC_DEFAULT  UINT32_C(0x47464342)         /* "BCFG" */
#define STORAGE_BLOCK_COMMIT_DEFAULT UINT64_C(0x314746434F4B4159) /* "1GFCOKAY" */
#define STORAGE_BLOCK_PAYLOAD_MAX    (64U)
#define STORAGE_BLOCK_RECORD_SIZE    (32U)

/*! \brief 块存储操作结果码 */
typedef enum {
    STORAGE_BLOCK_OK = 0,   /*!< 操作成功 */
    STORAGE_BLOCK_EMPTY,    /*!< 双扇区均为空白擦除态 (全 0xFF) */
    STORAGE_BLOCK_CORRUPT,  /*!< 数据损坏、CRC 失败或双槽同代内容冲突 */
    STORAGE_BLOCK_IO,       /*!< 底层 Flash 读/写/擦除 IO 错误 */
    STORAGE_BLOCK_INVALID,  /*!< 非法配置或空指针参数 */
    STORAGE_BLOCK_EXHAUSTED /*!< Generation 代次已达 UINT32_MAX 上限 */
} StorageBlock_Result_t;

/*! \brief 双副本块存储几何与硬件注入配置 */
typedef struct {
    const StorageHwOps_t *hw_ops;       /*!< 底层 Flash 操作表 (必填) */
    void                 *hw_ctx;       /*!< 透传给 hw_ops 的实例上下文 (可为 NULL) */
    uint32_t              base_addr;    /*!< Slot 0 起始物理地址 (Slot 1 = base_addr + block_size) */
    uint32_t              block_size;   /*!< 单个副本扇区字节大小 (例如 4096) */
    uint32_t              magic;        /*!< 业务魔数 */
    uint64_t              commit_token; /*!< 64-bit 两阶段提交标记 */
    uint16_t              payload_size; /*!< 有效载荷字节数 (<= STORAGE_BLOCK_PAYLOAD_MAX，0 表示默认 4) */
} StorageBlock_Config_t;

/*! \brief 读出的最新有效块记录快照 */
typedef struct {
    uint8_t  payload[STORAGE_BLOCK_PAYLOAD_MAX];
    uint16_t payload_len;
    uint32_t generation;
} StorageBlock_Snapshot_t;

/*!
    \brief      扫描双副本并读取最新有效记录
    \param[in]  p_cfg: 块存储配置与硬件操作表
    \param[out] p_out_snapshot: 输出最新有效记录快照
    \return     StorageBlock_Result_t
*/
StorageBlock_Result_t StorageBlock_Read(const StorageBlock_Config_t *p_cfg,
                                        StorageBlock_Snapshot_t *p_out_snapshot);

/*!
    \brief      向对侧闲置/较旧扇区两阶段写入新记录（若内容未变则免擦除直接返回 OK）
    \param[in]  p_cfg: 块存储配置与硬件操作表
    \param[in]  p_payload: 有效载荷字节数组 (长度为 p_cfg->payload_size，为 0 时按 4 字节处理)
    \return     StorageBlock_Result_t
*/
StorageBlock_Result_t StorageBlock_Write(const StorageBlock_Config_t *p_cfg,
                                         const uint8_t *p_payload);

#ifdef __cplusplus
}
#endif

#endif /* PLAT_STORAGE_STORAGE_BLOCK_H */
