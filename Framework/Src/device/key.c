#include "device/key.h"

#include "FreeRTOS.h"
#include "task.h"
#include <stdint.h>

#include "bsp/gpio.h"

#define KEY_DEBOUNCE_MS 30U

static bool rawPressed, stablePressed;
static uint32_t changedAt_ms;

void key_init(void) {
  rawPressed = stablePressed = !gpio_read(GPIO_KEY);
  changedAt_ms = xTaskGetTickCount();
}

bool key_pollPress(void) {
  bool pressed = !gpio_read(GPIO_KEY);
  uint32_t now_ms = xTaskGetTickCount();
  if (pressed != rawPressed) {
    rawPressed = pressed;
    changedAt_ms = now_ms;
  }
  if (rawPressed == stablePressed)
    return false;
  if ((uint32_t)(now_ms - changedAt_ms) < KEY_DEBOUNCE_MS)
    return false;

  /* 确认状态变化后消费按压，持有和重复轮询均不重复产生事件。 */
  stablePressed = rawPressed;
  return stablePressed;
}
