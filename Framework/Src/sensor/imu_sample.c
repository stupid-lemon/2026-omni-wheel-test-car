#include "sensor/imu_sample.h"

#include "device/bmi088.h"

static bmi088_event_t consumedAccel, consumedGyro;

void imu_sample_discardPending(void) {
  bmi088_getEvents(&consumedAccel, &consumedGyro);
}

uint64_t imu_sample_lastGyroTime(void) {
  return consumedGyro.timeUs;
}

/* The before/after sequence check rejects reads overlapping the next same-source DRDY. */
int imu_sample_accel(float raw_m_s2[3], uint64_t *sample_us) {
  bmi088_event_t before, gyro, after;
  bmi088_getEvents(&before, &gyro);
  if (before.sequence == consumedAccel.sequence)
    return 1;
  consumedAccel = before;
  if (bmi088_readAccel(raw_m_s2) != 0)
    return -1;
  /* 读取期间出现新事件时丢弃结果，避免混合样本。 */
  bmi088_getEvents(&after, &gyro);
  if (after.sequence != before.sequence)
    return 1;
  *sample_us = before.timeUs;
  return 0;
}

int imu_sample_gyro(float raw_rad_s[3], uint64_t *sample_us) {
  bmi088_event_t accel, before, after;
  bmi088_getEvents(&accel, &before);
  if (before.sequence == consumedGyro.sequence)
    return 1;
  consumedGyro = before;
  if (bmi088_readGyro(raw_rad_s) != 0)
    return -1;
  bmi088_getEvents(&accel, &after);
  if (after.sequence != before.sequence)
    return 1;
  *sample_us = before.timeUs;
  return 0;
}
