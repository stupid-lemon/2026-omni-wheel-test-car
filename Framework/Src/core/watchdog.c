#include "core/watchdog.h"

#include "core/panic.h"

#include "FreeRTOS.h"
#include "task.h"

#define WATCHDOG_CAPACITY 64U
#define WATCHDOG_SCAN_MS 1U
#define WATCHDOG_PRIORITY 34U
#define WATCHDOG_STACK_WORDS 256U

static watchdog_t onlineFlags[WATCHDOG_CAPACITY];
static unsigned count;

static void watchTask(void *argument) {
  (void)argument;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(WATCHDOG_SCAN_MS));
    vTaskSuspendAll();
    uint32_t now_ms = xTaskGetTickCount();
    for (unsigned i = 0; i < count; ++i) {
      watchdog_t *watchdog = &onlineFlags[i];
      if (watchdog->status && (int32_t)(now_ms - watchdog->deadline_ms) >= 0)
        watchdog->status = 0;
    }
    (void)xTaskResumeAll();
  }
}

void watchdog_init(void) {
  if (xTaskCreate(watchTask, "watchdog", WATCHDOG_STACK_WORDS, NULL, WATCHDOG_PRIORITY, NULL) != pdPASS)
    panic("Watchdog task creation failed");
}

watchdog_t *watchdog_register(uint32_t timeout_ms) {
  if (timeout_ms == 0U || timeout_ms > INT32_MAX)
    panic("Watchdog timeout invalid");
  vTaskSuspendAll();
  if (count == WATCHDOG_CAPACITY)
    panic("Watchdog capacity exhausted");
  watchdog_t *watchdog = &onlineFlags[count++];
  watchdog->timeout_ms = timeout_ms;
  (void)xTaskResumeAll();
  return watchdog;
}

void watchdog_feed(watchdog_t *watchdog, uint32_t receivedAt_ms) {
  vTaskSuspendAll();
  uint32_t timeout_ms = watchdog->timeout_ms;
  watchdog->deadline_ms = receivedAt_ms + timeout_ms;
  watchdog->status = (uint32_t)(xTaskGetTickCount() - receivedAt_ms) < timeout_ms;
  (void)xTaskResumeAll();
}

void watchdog_expire(watchdog_t *watchdog) {
  vTaskSuspendAll();
  watchdog->status = 0;
  (void)xTaskResumeAll();
}
