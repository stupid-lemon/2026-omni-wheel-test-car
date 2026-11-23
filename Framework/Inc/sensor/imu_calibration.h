/** @file sensor/imu_calibration.h */
#ifndef RMCB_IMU_CALIBRATION_H_
#define RMCB_IMU_CALIBRATION_H_

#include <stdint.h>

/** 保存到 Flash 的 IMU 校准负载。 */
typedef struct {
  uint32_t version;       /**< 记录格式版本。 */
  uint32_t config;        /**< 传感器量程及采样配置标识。 */
  float bias_rad_s[3];    /**< 传感器坐标系三轴陀螺零偏，rad/s。 */
  float temperature_degC; /**< 复核完成时最近一次有效温度，°C。 */
} imu_calibration_t;

/** 检查记录版本、配置、温度和零偏范围。1 有效，0 无效。 */
int imu_calibration_valid(const imu_calibration_t *record);
/** 初始化任务串行调用并等待校准完成，期间保持机体静止。调用线程负责指示灯和重试，
 * 调用线程观察独立温控任务发布的稳温状态；动态实时任务执行 3 s 测量和 400 ms 复核。每轮任务发布结果后挂起，由调用线程删除，调用线程返回通过复核的记录；温控故障停机。 */
imu_calibration_t imu_calibration_run(void);

#endif
