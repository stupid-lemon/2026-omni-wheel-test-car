#include "device/key.h"

#include "FreeRTOS.h"
#include "task.h"
#include <stdint.h>

#include "bsp/gpio.h"
#include "core/panic.h"

#define KEY_DEBOUNCE_MS 30U

static bool stableHigh;
static uint32_t changedAt_ms;
static key_callback_t subscriber;
static void *subscriberContext;

static void edge(gpio_t source, bool high, void *context) {
  (void)source;
  (void)context;
  key_callback_t callback = NULL;
  void *callbackContext = NULL;
  UBaseType_t mask = taskENTER_CRITICAL_FROM_ISR();
  uint32_t now_ms = xTaskGetTickCountFromISR();
  if (high != stableHigh && (uint32_t)(now_ms - changedAt_ms) >= KEY_DEBOUNCE_MS) {
    stableHigh = high;
    changedAt_ms = now_ms;
    callback = subscriber;
    callbackContext = subscriberContext;
  }
  taskEXIT_CRITICAL_FROM_ISR(mask);
  if (callback) {
    callback(high, callbackContext);
  }
}

void key_init(void) {
  taskENTER_CRITICAL();
  stableHigh = gpio_read(GPIO_KEY);
  changedAt_ms = xTaskGetTickCount() - KEY_DEBOUNCE_MS;
  gpio_registerIrq(GPIO_KEY, edge, NULL);
  taskEXIT_CRITICAL();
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
