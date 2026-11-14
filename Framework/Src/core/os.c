#include "core/os.h"

#include "FreeRTOS.h"
#include "task.h"
#include <stddef.h>

#include "core/panic.h"

void os_createTask(const char *name, os_entry_t entry, void *argument, uint32_t stackWords, os_priority_t priority) {
  if (!name || !name[0])
    panic("OS invalid task config");
  if (!entry)
    panic("OS invalid task config");
  if (stackWords < 128U || stackWords > UINT16_MAX)
    panic("OS invalid task config");

  switch (priority) {
  case OS_PRIORITY_LOW:
  case OS_PRIORITY_BELOW_NORMAL:
  case OS_PRIORITY_NORMAL:
  case OS_PRIORITY_ABOVE_NORMAL:
  case OS_PRIORITY_HIGH:
  case OS_PRIORITY_REALTIME:
    break;
  default:
    panic("OS invalid task priority");
  }
  if ((unsigned)priority >= configMAX_PRIORITIES)
    panic("OS task priority unavailable");

  if (xTaskCreate(entry, name, (configSTACK_DEPTH_TYPE)stackWords, argument, (UBaseType_t)priority, NULL) != pdPASS)
    panic("OS task create failed");
}

uint32_t os_getTime(void) { return xTaskGetTickCount(); }

int32_t os_lockScheduler(void) {
  if (xTaskGetSchedulerState() == taskSCHEDULER_SUSPENDED)
    return 1;

  vTaskSuspendAll();
  return 0;
}

void os_restoreScheduler(int32_t previous) {
  if (previous != 0 && previous != 1)
    panic("OS invalid scheduler restore");

  if (previous == 0) {
    (void)xTaskResumeAll();
  }
}

void os_delay(uint32_t delay_ms) {
  if (delay_ms != 0) {
    vTaskDelay(delay_ms);
  }
}

void os_delayUntil(uint32_t deadline_ms) {
  TickType_t now_ms = xTaskGetTickCount();
  TickType_t remaining_ms = deadline_ms - now_ms;

  /* 只等待回绕窗口内尚未到达的绝对时刻。 */
  if (remaining_ms != 0 && remaining_ms < 0x80000000U) {
    vTaskDelayUntil(&now_ms, remaining_ms);
  }
}
