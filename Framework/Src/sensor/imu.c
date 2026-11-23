#include "sensor/imu.h"

#include "FreeRTOS.h"
#include "task.h"

#include "bsp/flash.h"
#include "bsp/gpio.h"
#include "core/dwt.h"
#include "debug/panic.h"
#include "device/bmi088.h"
#include "sensor/imu_calibration.h"
#include "sensor/imu_estimate.h"
#include "sensor/imu_heat.h"
#include "sensor/imu_sample.h"

#define CALIBRATION_KEY 1U

typedef struct {
  imu_t data;
  uint64_t gyro_us;
  uint64_t accel_us; /* 零表示尚无有效快照。 */
} imu_record_t;

static imu_record_t latest;
static unsigned char initialized;

void bmi088_init(void);

static void imuTask(void *argument) {
  (void)argument;
  for (;;) {
    (void)bmi088_wait(10U);
    imu_sample_t sample = {0};
    sample.accelResult = imu_sample_accel(sample.accel_m_s2, &sample.accel_us);
    sample.gyroResult = imu_sample_gyro(sample.gyro_rad_s, &sample.gyro_us);
    if (sample.accelResult < 0 || sample.gyroResult < 0)
      imu_heat_stop();
    imu_record_t next;
    int result = imu_estimate_step(&sample, &next.data, &next.accel_us);
    if (result > 0)
      continue;
    vTaskSuspendAll();
    if (result == 0) {
      next.gyro_us = sample.gyro_us;
      latest = next;
    } else {
      latest.accel_us = 0;
    }
    (void)xTaskResumeAll();
  }
}

/* 历史记录只保存零偏。用当前安装姿态建立倾角，并丢弃启动等待期间的旧事件。 */
static int readStartupTilt(quaternion_t *initial) {
  imu_sample_discardPending();
  TickType_t start = xTaskGetTickCount();
  while (xTaskGetTickCount() - start < pdMS_TO_TICKS(100U)) {
    (void)bmi088_wait(1U);
    float raw[3], body[3];
    uint64_t sample_us;
    int result = imu_sample_accel(raw, &sample_us);
    if (result < 0)
      return -1;
    if (result == 0) {
      if (imu_estimate_accel(raw, sample_us, body) != 0)
        return -1;
      *initial = imu_estimate_tilt(body);
      return 0;
    }
  }
  return -1;
}

void imu_init(void) {
  if (initialized)
    debug_panic("IMU already initialized");
  bmi088_init();
  imu_heat_strat();
  imu_estimate_prepare();
  vTaskDelay(pdMS_TO_TICKS(1000U));
  int keyPressed = !gpio_read(GPIO_KEY);
  imu_calibration_t record;
  if (keyPressed || flash_read(CALIBRATION_KEY, &record, sizeof(record)) != 0 || !imu_calibration_valid(&record)) {
    record = imu_calibration_run();
    (void)flash_write(CALIBRATION_KEY, &record, sizeof(record));
  }
  quaternion_t initial;
  if (readStartupTilt(&initial) != 0) {
    imu_heat_stop();
    debug_panic("IMU startup accel unavailable");
  }
  imu_estimate_start(&initial, record.bias_rad_s, imu_sample_lastGyroTime());
  vTaskSuspendAll();
  if (xTaskCreate(imuTask, "imu", 512U, NULL, 40, NULL) != pdPASS) {
    imu_heat_stop();
    debug_panic("IMU task create failed");
  }
  initialized = 1;
  (void)xTaskResumeAll();
}

int imu_getMeasure(imu_t *out) {
  if (!out || !initialized)
    debug_panic("IMU invalid read");
  vTaskSuspendAll();
  imu_record_t record = latest;
  (void)xTaskResumeAll();
  uint64_t now_us = dwt_getUs();
  if (!record.accel_us || now_us - record.accel_us > IMU_ACCEL_MAX_AGE_US ||
      now_us - record.gyro_us > IMU_MAX_INTERVAL_US)
    return -1;
  *out = record.data;
  return 0;
}
