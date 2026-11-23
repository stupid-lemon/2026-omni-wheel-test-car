/**
 * @file device/bmi088.h
 * @brief BMI088 测量与 DRDY 事件接口。
 *
 * @details
 * 初始化后由 IMU 服务持有。温控任务读温度、采样任务读加计和陀螺；bsp/spi 串行化寄存器事务，DRDY 由单个任务消费，NULL 或未初始化
 * panic；不提供反初始化或安装变换。温度寄存器约每 1.28 s 更新，重复读数不保证新样本，也不能单独检测传感器冻结。
 */

#ifndef RMCB_BMI088_H_
#define RMCB_BMI088_H_

#include <stdint.h>

/** 未校准、未滤波的传感器坐标系测量；不包含板安装矩阵。 */
typedef struct {
  float accel[3];    /**< m/s²，±3 g，800 Hz */
  float gyro[3];     /**< rad/s，±2000 °/s，1000 Hz，带宽 116 Hz */
  float temperature; /**< °C */
} bmi088_sample_t;

/** 读取加计、陀螺和温度；三次 SPI 事务不保证同步或新样本。
 * @param[out] sample 传感器坐标系加速度、角速度和温度快照。必须非空，失败保留输出。
 * @return 0 成功；-1 SPI 通信失败。
 */
int bmi088_read(bmi088_sample_t *sample);
/** 读取加计。
 * @param[out] out 传感器坐标系三轴加速度，m/s²。必须非空，失败保留输出。
 * @return 0 成功；-1 SPI 通信失败。
 */
int bmi088_readAccel(float out[3]);
/** 读取陀螺。
 * @param[out] out 传感器坐标系三轴角速度，rad/s。必须非空，失败保留输出。
 * @return 0 成功；-1 SPI 通信失败。
 */
int bmi088_readGyro(float out[3]);
/** 读取温度。
 * @param[out] out 传感器温度，°C。必须非空，失败保留输出。
 * @return 0 成功；-1 SPI 通信失败。
 */
int bmi088_readTemperature(float *out);

/** DRDY 事件快照；时间为中断服务时刻，不是传感器硬件捕获时间。 */

typedef struct {
  uint32_t sequence; /**< DRDY 事件序号，按 uint32_t 回绕。 */
  uint64_t timeUs;   /**< 最近一次中断服务的时间戳，微秒。 */
} bmi088_event_t;

/** 初始化后在任务中取得两路 DRDY 一致快照。
 * @param[out] accel 加计 DRDY 事件一致快照，非空。
 * @param[out] gyro 陀螺 DRDY 事件一致快照，非空。
 */
void bmi088_getEvents(bmi088_event_t *accel, bmi088_event_t *gyro);

/** 初始化后由唯一所有者在任务中等待任一 DRDY；静态二值信号量由 ISR 直接释放，不经过 timer 服务。
 * 多个事件可合并为一次唤醒，不缓存样本；以 getEvents 的序号和时间判断更新。
 * @param[in] timeoutMs 有限等待时间，毫秒，范围 1..UINT32_MAX-1。
 * @return 0 检测到事件；-1 有限超时。
 */
int bmi088_wait(uint32_t timeoutMs);

#endif /* RMCB_BMI088_H_ */
