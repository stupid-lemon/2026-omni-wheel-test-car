/** @file sensor/imu_sample.h */
#ifndef RMCB_IMU_SAMPLE_H_
#define RMCB_IMU_SAMPLE_H_

#include <stdint.h>

/* 一次 DRDY 唤醒取得的两路采集结果，不包含解算状态。两路结果分别沿用下方读取接口的返回码。 */
typedef struct {
  float accel_m_s2[3];
  float gyro_rad_s[3];
  uint64_t accel_us;
  uint64_t gyro_us;
  int accelResult;
  int gyroResult;
} imu_sample_t;

/* 0 新样本，1 无新事件或读取时被覆盖，-1 总线错误。初始化后由采集线程独占。 */
int imu_sample_accel(float raw_m_s2[3], uint64_t *time_us);
int imu_sample_gyro(float raw_rad_s[3], uint64_t *time_us);
void imu_sample_discardPending(void);
uint64_t imu_sample_lastGyroTime(void);

#endif
