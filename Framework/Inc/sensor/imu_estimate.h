/** @file sensor/imu_estimate.h */
#ifndef RMCB_IMU_ESTIMATE_H_
#define RMCB_IMU_ESTIMATE_H_

#include "sensor/imu_sample.h"
#include "sensor/imu.h"

#define IMU_MAX_INTERVAL_US 100000ULL
#define IMU_ACCEL_MAX_AGE_US 5000ULL

/** 由机体系静止比力建立零航向倾角。 */
quaternion_t imu_estimate_tilt(const float body[3]);
void imu_estimate_prepare(void);
void imu_estimate_start(const quaternion_t *initial, const float bias[3], uint64_t time_us);
int imu_estimate_accel(const float raw[3], uint64_t time_us, float body[3]);
int imu_estimate_step(const imu_sample_t *sample, imu_t *out, uint64_t *accel_us);

#endif
