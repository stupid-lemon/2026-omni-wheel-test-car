#include "core/dwt.h"

#include "FreeRTOS.h"
#include "main.h"
#include "task.h"
#include "timers.h"

#include "core/panic.h"

/* M4 无 LAR 解锁，只需使能 DEMCR.TRCENA 与 DWT.CYCCNT。
 * 累计状态只由 accumulate() 推进，两条取时路径各持正确临界区。 */

static uint32_t lastCycle;
static uint32_t cyclesPer_us;
static uint64_t totalCycles;
static StaticTimer_t dwtTimer_cb;

static uint64_t accumulate(void) {
  /* 通过无符号差累计硬件计数，跨越一次 CYCCNT 回绕。 */
  uint32_t now = DWT->CYCCNT;
  totalCycles += (uint32_t)(now - lastCycle);
  lastCycle = now;

  return totalCycles / cyclesPer_us;
}

static void keepAlive(TimerHandle_t timer) {
  (void)timer;
  (void)dwt_getUs();
}

void dwt_init(void) {
  /* 启用 CPU 周期计数，并建立累计时间基准。 */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  lastCycle = DWT->CYCCNT;
  totalCycles = 0;
  cyclesPer_us = SystemCoreClock / 1000000U;

  /* 周期读取防止两次累计之间跨过完整硬件计数周期。 */
  TimerHandle_t timer = xTimerCreateStatic("dwt", pdMS_TO_TICKS(1000U), pdTRUE, NULL, keepAlive, &dwtTimer_cb);
  if (!timer)
    panic("DWT timer create failed");
  if (xTimerStart(timer, 0U) != pdPASS)
    panic("DWT timer start failed");
}

uint64_t dwt_getUs(void) {
  if (!cyclesPer_us)
    panic("DWT fatal error");

  taskENTER_CRITICAL();
  uint64_t time_us = accumulate();
  taskEXIT_CRITICAL();

  return time_us;
}

uint64_t dwt_getUsFromIsr(void) {
  if (!cyclesPer_us)
    panic("DWT fatal error");

  UBaseType_t key = taskENTER_CRITICAL_FROM_ISR();
  uint64_t time_us = accumulate();
  taskEXIT_CRITICAL_FROM_ISR(key);

  return time_us;
}

void dwt_delayUs(uint32_t duration_us) {
  if (duration_us > 1000U || !cyclesPer_us)
    panic("DWT fatal error");

  uint32_t start = DWT->CYCCNT;
  uint32_t cycles = duration_us * cyclesPer_us;

  while ((uint32_t)(DWT->CYCCNT - start) < cycles) {
    __NOP();
  }
}
