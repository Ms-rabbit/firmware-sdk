/*!
    \file       status.h
    \brief      团队统一通用状态码定义 (C11 / C++17 通用，对齐 STD-COD-EMB-001)
    \details    1. 所有常规可失败自研公共接口推荐统一返回 Status_t；
                2. 若某领域存在细粒度业务状态分流（如电机调度 SendResult），允许定义专用强类型
                   C++ enum class，并在模块文档中说明契约。
*/
#ifndef PLAT_BASE_STATUS_H
#define PLAT_BASE_STATUS_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*! \brief 通用操作状态反馈枚举（对齐 STD-COD-EMB-001 §2.4） */
typedef enum {
    STATUS_OK = 0x00,           /*!< 执行成功 */
    STATUS_ERR_PARAM = 0x01,    /*!< 非法参数 / 空指针 */
    STATUS_ERR_TIMEOUT = 0x02,  /*!< 通信或操作超时 */
    STATUS_ERR_BUSY = 0x03,     /*!< 资源被占用 / 状态机忙 */
    STATUS_ERR_HARDWARE = 0x04, /*!< 外设无响应 / 硬件故障 */
    STATUS_ERR_RANGE = 0x05,    /*!< 数值越界 / NaN 异常 */
    STATUS_ERR_FAULT = 0x06     /*!< 安全保护锁存状态 */
} Status_t;

/*! \brief 判断状态码是否为成功态（纯内存无副作用） */
static inline bool Status_IsOk(Status_t status) {
    return status == STATUS_OK;
}

/*! \brief 获取状态码对应的只读静态名称字符串（驻留 .rodata，零堆分配） */
static inline const char *Status_GetName(Status_t status) {
    switch (status) {
        case STATUS_OK:
            return "OK";
        case STATUS_ERR_PARAM:
            return "ERR_PARAM";
        case STATUS_ERR_TIMEOUT:
            return "ERR_TIMEOUT";
        case STATUS_ERR_BUSY:
            return "ERR_BUSY";
        case STATUS_ERR_HARDWARE:
            return "ERR_HARDWARE";
        case STATUS_ERR_RANGE:
            return "ERR_RANGE";
        case STATUS_ERR_FAULT:
            return "ERR_FAULT";
        default:
            return "ERR_UNKNOWN";
    }
}

#ifdef __cplusplus
}
#endif

#ifdef __cplusplus
namespace plat::base {

using Status = ::Status_t;

constexpr bool isOk(Status status) noexcept {
    return status == STATUS_OK;
}

}  // namespace plat::base
#endif

#endif /* PLAT_BASE_STATUS_H */
