#include "sensor/imu_calibration.h"

#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stdint.h>

#include "core/os.h"
#include "debug/panic.h"
#include "device/bmi088.h"
#include "device/led.h"
#include "sensor/imu_heat.h"
#include "sensor/imu_sample.h"

#define IMU_CALIBRATION_LED_HALF_PERIOD_MS 125U
#define CALIBRATION_VERSION 3U
#define IMU_CALIBRATION_BIAS_TOLERANCE 0.01f
/* BMI088 +/-3g, 800Hz; +/-2000deg/s, 1000Hz/116Hz. */
#define CALIBRATION_CONFIG 0x0380F074U

#define IMU_CALIBRATION_GYRO_LIMIT 0.15f
#define IMU_CALIBRATION_GYRO_SPAN 0.05f
#define IMU_CALIBRATION_ACCEL_MIN 8.0f
#define IMU_CALIBRATION_ACCEL_MAX 11.6f

typedef struct {
  float sum_rad_s[3];
  float low_rad_s[3];
  float high_rad_s[3];
  uint32_t count;
} gyro_samples_t;

typedef struct {
  uint32_t accelCount;
  gyro_samples_t gyro;
} stationary_samples_t;

static int countStationaryAccel(uint32_t *count) {
  float raw[3];
  uint64_t sample_us;
  int result = imu_sample_accel(raw, &sample_us);
  if (result > 0)
    return 0;
  if (result < 0)
    return -1;
  float norm_m_s2 = hypotf(hypotf(raw[0], raw[1]), raw[2]);
  if (norm_m_s2 < IMU_CALIBRATION_ACCEL_MIN || norm_m_s2 > IMU_CALIBRATION_ACCEL_MAX)
    return -1;
  ++*count;
  return 0;
}

static int accumulateGyro(gyro_samples_t *gyro) {
  float raw_rad_s[3];
  uint64_t sample_us;
  int result = imu_sample_gyro(raw_rad_s, &sample_us);
  if (result < 0)
    return -1;
  if (result > 0)
    return 0;
  for (unsigned i = 0; i < 3; ++i) {
    if (fabsf(raw_rad_s[i]) > IMU_CALIBRATION_GYRO_LIMIT)
      return -1;
    if (!gyro->count || raw_rad_s[i] < gyro->low_rad_s[i]) {
      gyro->low_rad_s[i] = raw_rad_s[i];
    }
    if (!gyro->count || raw_rad_s[i] > gyro->high_rad_s[i]) {
      gyro->high_rad_s[i] = raw_rad_s[i];
    }
    if (gyro->high_rad_s[i] - gyro->low_rad_s[i] > IMU_CALIBRATION_GYRO_SPAN)
      return -1;
    gyro->sum_rad_s[i] += raw_rad_s[i];
  }
  ++gyro->count;
  return 0;
}

int imu_calibration_valid(const imu_calibration_t *record) {
  if (record->version != CALIBRATION_VERSION)
    return 0;
  if (record->config != CALIBRATION_CONFIG)
    return 0;
  if (!(record->temperature_degC >= IMU_HEAT_STABLE_MIN))
    return 0;
  if (!(record->temperature_degC <= IMU_HEAT_STABLE_MAX))
    return 0;
  for (unsigned i = 0; i < 3; ++i) {
    if (!(fabsf(record->bias_rad_s[i]) <= IMU_CALIBRATION_GYRO_LIMIT))
      return 0;
  }
  return 1;
}

static int sampleUntil(stationary_samples_t *samples, TickType_t start, TickType_t elapsed) {
  while (xTaskGetTickCount() - start < elapsed) {
    (void)bmi088_wait(10U);
    if (imu_heat_status() != 1 || countStationaryAccel(&samples->accelCount) != 0 ||
        accumulateGyro(&samples->gyro) != 0)
      return -1;
  }
  return 0;
}

static int measureBias(const stationary_samples_t *samples, imu_calibration_t *record) {
  if (samples->gyro.count < 2400U || samples->accelCount < 1500U)
    return -1;
  for (unsigned i = 0; i < 3; ++i) {
    record->bias_rad_s[i] = samples->gyro.sum_rad_s[i] / (float)samples->gyro.count;
    if (!(fabsf(record->bias_rad_s[i]) <= IMU_CALIBRATION_GYRO_LIMIT))
      return -1;
  }
  return 0;
}

static int verifyBias(const stationary_samples_t *samples, const imu_calibration_t *record) {
  if (samples->gyro.count < 320U || samples->accelCount < 200U)
    return -1;
  for (unsigned i = 0; i < 3; ++i) {
    float mean = samples->gyro.sum_rad_s[i] / (float)samples->gyro.count;
    if (!(fabsf(mean) <= IMU_CALIBRATION_GYRO_LIMIT && fabsf(mean - record->bias_rad_s[i]) <= IMU_CALIBRATION_BIAS_TOLERANCE))
      return -1;
  }
  return 0;
}

typedef struct {
  imu_calibration_t record;
  unsigned char success;
} calibration_result_t;

static void calibrationTask(void *argument) {
  calibration_result_t *result = argument;
  stationary_samples_t measurement = {0};
  imu_sample_discardPending();
  TickType_t start = xTaskGetTickCount();
  if (sampleUntil(&measurement, start, pdMS_TO_TICKS(3000U)) != 0)
    vTaskSuspend(NULL);
  imu_calibration_t record = {.version = CALIBRATION_VERSION, .config = CALIBRATION_CONFIG};
  if (measureBias(&measurement, &record) != 0)
    vTaskSuspend(NULL);

  stationary_samples_t verification = {0};
  imu_sample_discardPending();
  start = xTaskGetTickCount();
  if (sampleUntil(&verification, start, pdMS_TO_TICKS(400U)) != 0)
    vTaskSuspend(NULL);
  if (verifyBias(&verification, &record) != 0)
    vTaskSuspend(NULL);
  result->record = record;
  result->success = 1;
  vTaskSuspend(NULL);
}

static int calibrationHeatReady(void) {
  int status = imu_heat_status();
  if (status < 0)
    debug_panic("IMU calibration temperature invalid");
  return status;
}

imu_calibration_t imu_calibration_run(void) {
  int blueOn = 0;
  int yellowOn = 0;
  for (;;) {
    if (!calibrationHeatReady()) {
      led_setColor(255U, 255U, 0U, 0.5f);
      yellowOn = 1;
      blueOn = 0;
      do {
        vTaskDelay(pdMS_TO_TICKS(10U));
      } while (!calibrationHeatReady());
    }
    calibration_result_t result = {0};
    TaskHandle_t worker;
    if (xTaskCreate(calibrationTask, "imuCalibrate", 512U, &result, OS_PRIORITY_REALTIME, &worker) != pdPASS) {
      imu_heat_stop();
      debug_panic("IMU calibration task setup failed");
    }
    do {
      if (calibrationHeatReady()) {
        blueOn = !blueOn;
        led_setColor(0U, 0U, blueOn ? 255U : 0U, 0.5f);
        yellowOn = 0;
      } else if (!yellowOn) {
        led_setColor(255U, 255U, 0U, 0.5f);
        yellowOn = 1;
        blueOn = 0;
      }
      vTaskDelay(pdMS_TO_TICKS(IMU_CALIBRATION_LED_HALF_PERIOD_MS));
    } while (eTaskGetState(worker) != eSuspended);
    vTaskDelete(worker);
    if (result.success && imu_heat_getStableTemperature(&result.record.temperature_degC) == 0) {
      led_off();
      return result.record;
    }
  }
}
