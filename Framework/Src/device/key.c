#include "device/key.h"

#include "FreeRTOS.h"
#include "task.h"
#include <stdint.h>

#include "bsp/gpio.h"
#include "core/panic.h"

#define KEY_DEBOUNCE_MS 30U

static int stableHigh;
static key_callback_t subscriber;
static void *subscriberContext;

static void keyTask(void *argument) {
  (void)argument;
  int candidateHigh = stableHigh;
  uint32_t changedAt_ms = xTaskGetTickCount();
  for (;;) {
    int high = gpio_read(GPIO_KEY);
    uint32_t now_ms = xTaskGetTickCount();
    if (high != candidateHigh) {
      candidateHigh = high;
      changedAt_ms = now_ms;
    }
    /* 发布与短回调共同持调度锁，取消订阅返回后不会留下旧回调。 */
    vTaskSuspendAll();
    if (high != stableHigh && (uint32_t)(now_ms - changedAt_ms) >= KEY_DEBOUNCE_MS) {
      stableHigh = high;
      if (subscriber) {
        subscriber(high, subscriberContext);
      }
    }
    (void)xTaskResumeAll();
    vTaskDelay(pdMS_TO_TICKS(1U));
  }
}

void key_init(void) {
  stableHigh = gpio_read(GPIO_KEY);
  if (xTaskCreate(keyTask, "key", 256U, NULL, 16, NULL) != pdPASS)
    panic("KEY task creation failed");
}

key_state_t key_get(void) {
  taskENTER_CRITICAL();
  key_state_t state = stableHigh ? KEY_STATE_UNPASSED : KEY_STATE_PASSED;
  taskEXIT_CRITICAL();
  return state;
}

void key_subscribe(key_callback_t callback, void *context) {
  taskENTER_CRITICAL();
  if (!callback || subscriber)
    panic("KEY invalid subscription");
  subscriber = callback;
  subscriberContext = context;
  taskEXIT_CRITICAL();
}

void key_unsubscribe(void) {
  taskENTER_CRITICAL();
  subscriber = NULL;
  subscriberContext = NULL;
  taskEXIT_CRITICAL();
}
