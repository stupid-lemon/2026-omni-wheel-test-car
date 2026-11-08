#include "motor/service.h"

#include "FreeRTOS.h"
#include "runtime.h"
#include "task.h"
#include <stdbool.h>
#include <stddef.h>

#include "debug/log.h"

#define MOTOR_CAPACITY 16U
#define MOTOR_STACK_WORDS 512U

static struct {
  void (*process)(void *);
  void *context;
} entries[MOTOR_CAPACITY];
static size_t count;
static bool started;

void motorRuntime_requireRegistration(void) {
  if (!started)
    debug_panic("Motor service not initialized");
}

void motorRuntime_register(void (*process)(void *), void *context) {
  motorRuntime_requireRegistration();
  if (!process)
    debug_panic("Motor registration invalid/budget");
  if (!context)
    debug_panic("Motor registration invalid/budget");
  if (count == MOTOR_CAPACITY)
    debug_panic("Motor registration invalid/budget");
  entries[count].process = process;
  entries[count++].context = context;
}

static void motorTask(void *argument) {
  (void)argument;
  uint32_t next_ms = xTaskGetTickCount();
  for (;;) {
    for (size_t i = 0;; ++i) {
      vTaskSuspendAll();
      if (i == count) {
        (void)xTaskResumeAll();
        break;
      }
      entries[i].process(entries[i].context);
      (void)xTaskResumeAll();
    }
    next_ms++;
    uint32_t now_ms = xTaskGetTickCount();
    if ((int32_t)(now_ms - next_ms) >= 0) {
      next_ms = now_ms + 1U;
    }
    TickType_t waitFrom_ms = xTaskGetTickCount();
    if ((int32_t)(next_ms - waitFrom_ms) > 0) {
      vTaskDelayUntil(&waitFrom_ms, next_ms - waitFrom_ms);
    }
  }
}

void motor_init(void) {
  if (started)
    debug_panic("Motor service already initialized");
  started = true;
  if (xTaskCreate(motorTask, "motor", MOTOR_STACK_WORDS, NULL, 32, NULL) != pdPASS)
    debug_panic("Motor task creation failed");
}
