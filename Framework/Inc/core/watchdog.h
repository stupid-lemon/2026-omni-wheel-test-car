#ifndef RMCB_WATCHDOG_H_
#define RMCB_WATCHDOG_H_

#include <stdint.h>

/** Read the online status of a created device instance in task context. */
#define IS_ONLINE(device) ((device).online->status)

/** Registered watchdog state. Its address is valid for the firmware lifetime.
 * Only the watchdog module accesses deadline_ms and timeout_ms.
 * Callers read status in task context. Hold the task scheduler lock when reading
 * it together with other shared state.
 */
typedef struct {
  volatile unsigned char status;
  uint32_t deadline_ms;
  uint32_t timeout_ms;
} watchdog_t;

/** Register an initially offline instance. Timeout is in RTOS milliseconds, from 1 through INT32_MAX. */
watchdog_t *watchdog_register(uint32_t timeout_ms);

/** Renew a registered handle from the event's RTOS timestamp.
 * An expired event leaves the instance offline.
 */
void watchdog_feed(watchdog_t *watchdog, uint32_t receivedAt_ms);

/** Immediately mark a registered watchdog offline. A later feed can restore it. */
void watchdog_expire(watchdog_t *watchdog);

#endif /* RMCB_WATCHDOG_H_ */
