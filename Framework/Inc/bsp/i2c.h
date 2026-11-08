/**
 * @file bsp/i2c.h
 * @brief I2C3 阻塞式读写（IST8310，板级抽象）
 */

#ifndef RMCB_I2C_H_
#define RMCB_I2C_H_

/**
 * @note 任务上下文，由调用方保证；契约违例调用 panic，可恢复错误计数并返回失败。
 *       超时必须为 1..UINT32_MAX-1。等锁和 HAL 传输分别使用此预算。
 *       超时不是整个调用的总预算。缓冲须在调用期间有效。
 *       接收失败时缓冲可能已部分更新，不保证保持原值。
 */

#include <stdint.h>

/**
 * @brief 原始读
 * @param[in] dev_addr7 7 位器件地址
 * @param[out] rx 接收缓冲，必须非空
 * @param[in] length 字节数，必须 > 0
 * @param[in] timeout_ms 有限超时，不允许无限等待
 * @return 0 成功；-1 等锁超时、收发超时或 HAL 错误
 * @note 总线由静态互斥锁串行化；仅限任务上下文调用。
 */
int i2c_read(uint8_t dev_addr7, uint8_t *rx, uint16_t length, uint32_t timeout_ms);

/**
 * @brief 原始写
 * @param[in] dev_addr7 7 位器件地址
 * @param[in] data 发送数据，必须非空
 * @param[in] length 字节数，必须 > 0
 * @param[in] timeout_ms 有限超时
 * @return 0 成功；-1 等锁超时、收发超时或 HAL 错误
 */
int i2c_write(uint8_t dev_addr7, const uint8_t *data, uint16_t length, uint32_t timeout_ms);

/**
 * @brief 寄存器读（写寄存器地址后重复起始，HAL Mem 语义）
 * @param[in] dev_addr7 7 位器件地址
 * @param[in] reg 8 位寄存器地址
 * @param[out] rx 接收缓冲，必须非空
 * @param[in] length 字节数，必须 > 0
 * @param[in] timeout_ms 有限超时
 * @return 0 成功；-1 等锁超时、收发超时或 HAL 错误
 * @note IST8310 寄存器自动递增读依赖此语义。
 */
int i2c_memRead(uint8_t dev_addr7, uint8_t reg, uint8_t *rx, uint16_t length, uint32_t timeout_ms);

/**
 * @brief 寄存器写（寄存器地址 + 数据连续写入）
 * @param[in] dev_addr7 7 位器件地址
 * @param[in] reg 8 位寄存器地址
 * @param[in] data 写入数据，必须非空
 * @param[in] length 字节数，必须 > 0
 * @param[in] timeout_ms 有限超时
 * @return 0 成功；-1 等锁超时、收发超时或 HAL 错误
 */
int i2c_memWrite(uint8_t dev_addr7, uint8_t reg, const uint8_t *data, uint16_t length, uint32_t timeout_ms);

/** 可恢复运行期错误次数；调试器直接查看。 */
typedef struct {
  uint32_t errors; /**< 可恢复的运行期错误累计次数。 */
} i2c_stats_t;
/** I2C3 可恢复错误统计，供调试观察。 */
extern volatile i2c_stats_t i2c_stats[1];

#endif /* RMCB_I2C_H_ */
