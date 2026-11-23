#include "sensor/imu_heat.h"

#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stdint.h>
#include "algorithm/pid.h"
#include "bsp/pwm.h"
#include "debug/panic.h"
#include "device/bmi088.h"

#define IMU_TEMPERATURE_PERIOD_MS 1300U
#define IMU_TEMPERATURE_MAX_GAP_MS 3000U
#define IMU_TEMPERATURE_PREHEAT 45.0f
#define IMU_TEMPERATURE_TARGET 47.5f
#define IMU_TEMPERATURE_CUTOFF 50.0f
#define IMU_TEMPERATURE_PREHEAT_DUTY 1.0f
#define IMU_TEMPERATURE_REGULATION_MAX_DUTY 0.5f
#define IMU_TEMPERATURE_STABLE_MS 10000U
#define IMU_TEMPERATURE_TIMEOUT_MS 300000U

typedef enum {
  IMU_TEMPERATURE_OFF,
  IMU_TEMPERATURE_PREHEATING,
  IMU_TEMPERATURE_REGULATING,
  IMU_TEMPERATURE_STABILIZING,
  IMU_TEMPERATURE_READY,
} heat_state_t;

static const pid_config_t temperaturePidConfig = {
    .kp = 0.05f,
    .ki = 0.005f,
    .outputMin = 0.0f,
    .outputMax = IMU_TEMPERATURE_REGULATION_MAX_DUTY,
    .integralLimit =
        {
            .enabled = 1,
            .min = 0.0f,
            .max = IMU_TEMPERATURE_REGULATION_MAX_DUTY,
        },
    .derivativeOnMeasurement = {.enabled = 1},
};

static pid_t temperaturePid;
static int heatingStarted, everReady;
static uint32_t heatingStart_ms, lastObservation_ms, stableSince_ms;
/* 仅供调试器观测，不作为跨任务查询接口。 */
static volatile float heaterDuty;

static volatile heat_state_t heatStatus;
static float lastTemperature_degC;
static uint32_t lastSample_ms;
static unsigned char lastSampleValid;

static TaskHandle_t heatWorker;

static void stopHeating(void) {
  heatStatus = IMU_TEMPERATURE_OFF;
  heatingStarted = 0;
  pwm_setDuty(PWM_HEATER, 0.0f);
  heaterDuty = 0.0f;
  (void)pwm_stop(PWM_HEATER);
}

static void heatTask(void *argument);

void imu_heat_strat(void) {
  if (heatWorker)
    debug_panic("IMU heat already started");
  pid_create(&temperaturePid, &temperaturePidConfig);
  everReady = 0;
  heatingStart_ms = lastObservation_ms = xTaskGetTickCount();
  heatStatus = IMU_TEMPERATURE_PREHEATING;
  if (xTaskCreate(heatTask, "imuHeat", 512U, NULL, 40, &heatWorker) != pdPASS) {
    stopHeating();
    debug_panic("IMU heat task create failed");
  }
}

static heat_state_t updateTemperature(heat_state_t state, float temperature_degC, uint32_t now_ms) {
  if (temperature_degC >= IMU_TEMPERATURE_CUTOFF ||
      (!everReady && now_ms - heatingStart_ms >= IMU_TEMPERATURE_TIMEOUT_MS))
    return IMU_TEMPERATURE_OFF;

  uint32_t elapsed_ms = now_ms - lastObservation_ms;
  lastObservation_ms = now_ms;

  const int inRange = temperature_degC >= IMU_HEAT_STABLE_MIN && temperature_degC <= IMU_HEAT_STABLE_MAX;

  switch (state) {
    case IMU_TEMPERATURE_PREHEATING:
      if (temperature_degC >= IMU_TEMPERATURE_PREHEAT) {
        float proportional = temperaturePidConfig.kp * (IMU_TEMPERATURE_TARGET - temperature_degC);
        pid_reset(&temperaturePid, fminf(heaterDuty, temperaturePidConfig.outputMax) - proportional);
        elapsed_ms = IMU_TEMPERATURE_PERIOD_MS;
        stableSince_ms = now_ms;
        state = inRange ? IMU_TEMPERATURE_STABILIZING : IMU_TEMPERATURE_REGULATING;
      }
      break;

    case IMU_TEMPERATURE_REGULATING:
      if (inRange) {
        stableSince_ms = now_ms;
        state = IMU_TEMPERATURE_STABILIZING;
      }
      break;

    case IMU_TEMPERATURE_STABILIZING:
      if (!inRange) {
        state = IMU_TEMPERATURE_REGULATING;
      } else if (now_ms - stableSince_ms >= IMU_TEMPERATURE_STABLE_MS) {
        everReady = 1;
        state = IMU_TEMPERATURE_READY;
      }
      break;

    case IMU_TEMPERATURE_READY:
      if (!inRange)
        state = IMU_TEMPERATURE_REGULATING;
      break;

    default:
      return IMU_TEMPERATURE_OFF;
  }

  float duty = IMU_TEMPERATURE_PREHEAT_DUTY;
  if (state != IMU_TEMPERATURE_PREHEATING)
    duty = pid_step(&temperaturePid, IMU_TEMPERATURE_TARGET, temperature_degC, (float)elapsed_ms * 0.001f);

  pwm_setDuty(PWM_HEATER, duty);
  heaterDuty = duty;
  if (!heatingStarted && duty > 0.0f) {
    if (pwm_start(PWM_HEATER) != 0)
      return IMU_TEMPERATURE_OFF;
    heatingStarted = 1;
  }

  return state;
}

static void heatTask(void *argument) {
  (void)argument;
  for (;;) {
    uint32_t sampledAt_ms = xTaskGetTickCount();
    float temperature_degC = 0.0f;
    int valid = bmi088_readTemperature(&temperature_degC) == 0;

    /* SPI 等待在锁外；一次控制更新与其他任务的故障关热串行执行。 */
    vTaskSuspendAll();
    heat_state_t status = heatStatus;
    if (status != IMU_TEMPERATURE_OFF) {
      uint32_t now_ms = xTaskGetTickCount();
      if (!valid || now_ms - lastObservation_ms > IMU_TEMPERATURE_MAX_GAP_MS)
        status = IMU_TEMPERATURE_OFF;
      else
        status = updateTemperature(status, temperature_degC, now_ms);
      if (status == IMU_TEMPERATURE_OFF)
        stopHeating();
    }
    heatStatus = status;
    lastTemperature_degC = temperature_degC;
    lastSample_ms = sampledAt_ms;
    lastSampleValid = valid;
    (void)xTaskResumeAll();
    vTaskDelay(pdMS_TO_TICKS(IMU_TEMPERATURE_PERIOD_MS));
  }
}

void imu_heat_stop(void) {
  vTaskSuspendAll();
  if (heatStatus != IMU_TEMPERATURE_OFF)
    stopHeating();
  (void)xTaskResumeAll();
}

int imu_heat_status(void) {
  heat_state_t state = heatStatus;
  if (state == IMU_TEMPERATURE_READY)
    return 1;
  return state == IMU_TEMPERATURE_OFF ? -1 : 0;
}

static int readTemperature(float *out, int requireStable) {
  if (!out)
    debug_panic("IMU invalid temperature read");
  taskENTER_CRITICAL();
  int valid = lastSampleValid && (!requireStable || heatStatus == IMU_TEMPERATURE_READY) &&
              (uint32_t)(xTaskGetTickCount() - lastSample_ms) <= IMU_TEMPERATURE_MAX_GAP_MS;
  if (valid)
    *out = lastTemperature_degC;
  taskEXIT_CRITICAL();
  return valid ? 0 : -1;
}

int imu_heat_getStableTemperature(float *out) { return readTemperature(out, 1); }

int imu_heat_getTemperature(float *out) { return readTemperature(out, 0); }
