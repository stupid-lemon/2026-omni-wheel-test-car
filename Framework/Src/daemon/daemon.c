#include "daemon/daemon.h"

#include "FreeRTOS.h"
#include "task.h"

#include "core/panic.h"
#include "device/key.h"
#include "device/led.h"

#define DAEMON_LED_UPDATE_MS 10U
#define DAEMON_LED_HALF_PERIOD_MS 1000U
#define DAEMON_LED_MIN_BRIGHTNESS 0.01f

static TaskHandle_t daemonTaskHandle;

static void onKeyChange(int high, void *context) {
  (void)context;
  if (!high) {
    xTaskNotifyGive(daemonTaskHandle);
  }
}

void daemon_run(void) {
  if (daemonTaskHandle != NULL)
    panic("Daemon already running");
  daemonTaskHandle = xTaskGetCurrentTaskHandle();
  led_setColor(0U, 0U, 255U, 1.0f);
  key_subscribe(onKeyChange, NULL);

  int enabled = 0;
  TickType_t cycleStart = 0;
  const TickType_t halfPeriod = pdMS_TO_TICKS(DAEMON_LED_HALF_PERIOD_MS);
  const TickType_t period = 2U * halfPeriod;
  for (;;) {
    const TickType_t wait = enabled ? pdMS_TO_TICKS(DAEMON_LED_UPDATE_MS) : portMAX_DELAY;
    if (ulTaskNotifyTake(pdFALSE, wait) != 0U) {
      enabled = !enabled;
      if (!enabled) {
        led_setColor(0U, 0U, 255U, 1.0f);
        continue;
      }
      cycleStart = xTaskGetTickCount();
    }
    if (!enabled)
      continue;

    const TickType_t elapsed = xTaskGetTickCount() - cycleStart;
    const TickType_t phase = elapsed % period;
    cycleStart += elapsed - phase;
    const TickType_t ramp = phase <= halfPeriod ? phase : period - phase;
    const float level = (float)ramp / (float)halfPeriod;
    /* 保留最低占空比，避免每轮谷底停止并重启 PWM。 */
    const float brightness = DAEMON_LED_MIN_BRIGHTNESS + (1.0f - DAEMON_LED_MIN_BRIGHTNESS) * level * level;
    led_setColor(0U, 255U, 0U, brightness);
  }
}
