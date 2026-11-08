/**
 * @file bsp/spi.h
 * @brief SPI1 主模式分段事务（BMI088，板级抽象）
 */

#ifndef RMCB_SPI_H_
#define RMCB_SPI_H_

/**
 * @note 任务上下文，由调用方保证；契约违例调用 panic，可恢复错误计数并返回失败。
 */

#include <stddef.h>
#include <stdint.h>

/** SPI 从设备（片选） */
typedef enum {
  SPI_IMU_ACC,  /**< BMI088 加速度计，CS = SPI1_CS_ACCEL (PA4) */
  SPI_IMU_GYRO, /**< BMI088 陀螺仪，CS = SPI1_CS_GYRO (PB0) */
  SPI_COUNT,
} spi_t;

/** 收发段描述 */
typedef struct {
  const uint8_t *tx; /**< 发送数据，NULL 时输出 0xFF */
  uint8_t *rx;       /**< 接收缓冲，NULL 时丢弃收到的字节 */
  uint16_t length;   /**< 段字节数，必须 > 0 */
} spi_segment_t;

/** 调试器可直读的统计（按片选分计） */
typedef struct {
  uint32_t transactions; /**< 成功事务数（transfer 计入） */
  uint32_t errors;       /**< HAL 启动失败或 DMA 错误通知次数 */
  uint32_t timeouts;     /**< 等锁或锁内整笔事务预算超时次数 */
} spi_stats_t;

/** 任务路径更新；调试器直接查看 */
extern volatile spi_stats_t spi_stats[SPI_COUNT];

/**
 * @brief 分段事务：一次片选内顺序执行多段收发
 * @param[in] device 片选
 * @param[in] segments 段数组
 * @param[in] count 段数，必须 > 0
 * @param[in] timeout_ms 必须为 1..UINT32_MAX-1。分别用于等锁和锁内整笔事务。
 * @return 0 成功；-1 等锁超时、收发超时或 HAL 错误
 * @note 静态互斥锁串行化总线，段间保持片选；计入 spi_stats[device]。
 *       段及缓冲在调用期间有效，内部使用 SRAM DMA 暂存并等待完成。
 *       DMA 完成由 ISR 释放静态二值信号量直接唤醒，不依赖 timer 服务；完成状态独立保存。
 *       等锁与锁内事务分别计时，不是调用总预算；超时同步中止 DMA 后释放片选，失败可部分更新 rx。
 *       所有段及 DMA 分块共享同一锁内预算，不因分块重置；下一分块开始时预算耗尽则不启动 DMA。
 */
int spi_transact(spi_t device, const spi_segment_t *segments, size_t count, uint32_t timeout_ms);

/**
 * @brief 单段收发（transact 的便捷封装）
 * @param[in] device 片选
 * @param[in] tx 发送数据，NULL 时输出 0xFF
 * @param[out] rx 接收缓冲，NULL 时丢弃
 * @param[in] length 字节数，必须 > 0
 * @param[in] timeout_ms 有限超时。约束和预算语义与 transact 相同。
 * @return 0 成功；-1 等锁超时、收发超时或 HAL 错误
 */
int spi_transfer(spi_t device, const uint8_t *tx, uint8_t *rx, uint16_t length, uint32_t timeout_ms);

#endif /* RMCB_SPI_H_ */
