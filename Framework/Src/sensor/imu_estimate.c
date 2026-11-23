#include "sensor/imu_estimate.h"

#include <math.h>
#include <string.h>

#include "algorithm/attitude.h"
#include "algorithm/smoother.h"
#include "core/dwt.h"

#define IMU_ATTITUDE_KP 2.0f
#define IMU_ATTITUDE_KI 0.0f
/* Fixed sensor-to-body installation; identity until the application mounting is defined. */
static const quaternion_t installation = {.w = 1.0f};

static struct {
  attitude_t filter;
  float gyroBias_rad_s[3];
  uint64_t lastSample_us;
  smoother_t accelFilters[3];
  float bodyAccel_m_s2[3], filteredAccel_m_s2[3];
  uint64_t accelTime_us;
  unsigned char yawAnchored;
  float previousYaw_rad;
  double totalYaw_rad;
} estimate;

quaternion_t imu_estimate_tilt(const float body[3]) {
  float roll = atan2f(body[1], body[2]);
  float pitch = atan2f(-body[0], hypotf(body[1], body[2]));
  return quaternion_fromEuler(roll, pitch, 0.0f);
}

void imu_estimate_prepare(void) {
  for (unsigned i = 0; i < 3; ++i) {
    smoother_create(&estimate.accelFilters[i], 0.01f);
  }
}

void imu_estimate_start(const quaternion_t *initial, const float bias[3], uint64_t time_us) {
  memcpy(estimate.gyroBias_rad_s, bias, sizeof(estimate.gyroBias_rad_s));
  attitude_create(&estimate.filter, initial, IMU_ATTITUDE_KP, IMU_ATTITUDE_KI);
  estimate.lastSample_us = time_us;
  estimate.yawAnchored = 1;
}

int imu_estimate_accel(const float raw_m_s2[3], uint64_t sample_us, float body[3]) {
  float body_m_s2[3], filtered_m_s2[3];
  vector_t rotated = quaternion_rotateVector(&installation, raw_m_s2);
  body_m_s2[0] = rotated.x;
  body_m_s2[1] = rotated.y;
  body_m_s2[2] = rotated.z;
  float dt_s = estimate.accelTime_us ? (float)(sample_us - estimate.accelTime_us) * 1e-6f : 0.00125f;
  if (dt_s <= 0.0f)
    return -1;
  smoother_t next[3];
  memcpy(next, estimate.accelFilters, sizeof(next));
  for (unsigned i = 0; i < 3; ++i) {
    filtered_m_s2[i] = smoother_step(&next[i], body_m_s2[i], dt_s);
  }
  memcpy(estimate.accelFilters, next, sizeof(next));
  memcpy(estimate.bodyAccel_m_s2, body_m_s2, sizeof(body_m_s2));
  memcpy(estimate.filteredAccel_m_s2, filtered_m_s2, sizeof(filtered_m_s2));
  estimate.accelTime_us = sample_us;
  if (body)
    memcpy(body, body_m_s2, sizeof(body_m_s2));
  return 0;
}

int imu_estimate_step(const imu_sample_t *sample, imu_t *out, uint64_t *accel_us) {
  if (sample->accelResult < 0 || sample->gyroResult < 0)
    return -1;
  if (sample->accelResult == 0 && imu_estimate_accel(sample->accel_m_s2, sample->accel_us, NULL) < 0)
    return -1;
  if (sample->gyroResult > 0)
    return 1;
  uint64_t sample_us = sample->gyro_us;
  uint64_t elapsed_us = sample_us - estimate.lastSample_us;
  estimate.lastSample_us = sample_us;
  if (elapsed_us == 0 || elapsed_us > IMU_MAX_INTERVAL_US || dwt_getUs() - sample_us > IMU_MAX_INTERVAL_US) {
    estimate.yawAnchored = 0;
    return -1;
  }
  imu_t data = {0};
  float corrected_rad_s[3];
  for (unsigned i = 0; i < 3; ++i) {
    corrected_rad_s[i] = sample->gyro_rad_s[i] - estimate.gyroBias_rad_s[i];
  }
  vector_t rotated = quaternion_rotateVector(&installation, corrected_rad_s);
  data.gyro[0] = rotated.x;
  data.gyro[1] = rotated.y;
  data.gyro[2] = rotated.z;
  memcpy(data.accel, estimate.bodyAccel_m_s2, sizeof(estimate.bodyAccel_m_s2));
  float zero_m_s2[3] = {0};
  /* Cache may be newer than this gyro if both events arrived while waking. */
  int freshAccel = estimate.accelTime_us && (estimate.accelTime_us > sample_us ? estimate.accelTime_us - sample_us : sample_us - estimate.accelTime_us) <=
                                        IMU_ACCEL_MAX_AGE_US;
  /* 先计算下一姿态，完成后再发布滤波器状态。 */
  attitude_t next = estimate.filter;
  data.orientation =
      attitude_step(&next, data.gyro, freshAccel ? estimate.filteredAccel_m_s2 : zero_m_s2, (float)elapsed_us * 1e-6f);
  euler_t angles = quaternion_toEuler(&next.orientation);
  double w = next.orientation.w, x = next.orientation.x, y = next.orientation.y, z = next.orientation.z;
  double ww = w * w, xx = x * x, yy = y * y, zz = z * z;
  double horizontal = hypot(ww + xx - yy - zz, 2.0 * (x * y + w * z));
  if (horizontal <= 1e-6 * (ww + xx + yy + zz)) {
    estimate.yawAnchored = 0;
  } else {
    if (estimate.yawAnchored) {
      estimate.totalYaw_rad += remainder((double)angles.yaw - estimate.previousYaw_rad, 6.2831853071795864769);
    }
    estimate.previousYaw_rad = angles.yaw;
    estimate.yawAnchored = 1;
  }
  estimate.filter = next;
  data.roll = angles.roll;
  data.pitch = angles.pitch;
  data.yaw = angles.yaw;
  data.totalYaw = estimate.totalYaw_rad;
  *accel_us = estimate.accelTime_us;
  *out = data;
  return 0;
}
