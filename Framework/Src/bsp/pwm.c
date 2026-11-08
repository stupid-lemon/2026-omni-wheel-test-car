#include "bsp/pwm.h"

#include "FreeRTOS.h"
#include "main.h"
#include "task.h"
#include <stdbool.h>

#include "core/panic.h"

extern TIM_HandleTypeDef htim1, htim3, htim4, htim5, htim8, htim10;

/* 表驱动：通道 → 定时器 / 逻辑通道，同定时器共享 PSC/ARR。
 * CB 板上 TIM3(激光) / TIM4(蜂鸣器) / TIM5(RGB) / TIM10(加热) 为固定用途，
 * 周期取 .ioc 默认值；TIM1 / TIM8(七路 PWM) 必须先 setPeriod 再启动。
 * 定时器时钟：APB 分频为 1 时等于 PCLK，否则 2×PCLK（F4 无 TIMPRE）。 */

typedef enum {
  PWM_TIM1,
  PWM_TIM3,
  PWM_TIM4,
  PWM_TIM5,
  PWM_TIM8,
  PWM_TIM10,
  PWM_TIMER_COUNT,
} pwm_timer_t;

/** PWM 逻辑通道的硬件映射与输出状态。 */
typedef struct {
  pwm_timer_t timer; /**< 本模块定时器映射表的索引。 */
  uint32_t channel;  /**< HAL 定时器通道编号。 */
  float duty;        /**< 保存的占空比，范围 0..1。 */
  bool started;      /**< 通道是否已启动。 */
} pwm_channel_t;

static TIM_HandleTypeDef *const timers[PWM_TIMER_COUNT] = {&htim1, &htim3, &htim4, &htim5, &htim8, &htim10};
static const bool onApb2[PWM_TIMER_COUNT] = {true, false, false, false, true, true};
/* 仅 TIM5 为 32 位 ARR，其余定时器 16 位。 */
static const uint64_t maxPeriod[PWM_TIMER_COUNT] = {65535U, 65535U, 65535U, UINT32_MAX, 65535U, 65535U};

static pwm_channel_t channels[PWM_COUNT] = {
    {PWM_TIM1, TIM_CHANNEL_1, 0.0f, false},  {PWM_TIM1, TIM_CHANNEL_2, 0.0f, false},
    {PWM_TIM1, TIM_CHANNEL_3, 0.0f, false},  {PWM_TIM1, TIM_CHANNEL_4, 0.0f, false},
    {PWM_TIM8, TIM_CHANNEL_1, 0.0f, false},  {PWM_TIM8, TIM_CHANNEL_2, 0.0f, false},
    {PWM_TIM8, TIM_CHANNEL_3, 0.0f, false},  {PWM_TIM3, TIM_CHANNEL_3, 0.0f, false},
    {PWM_TIM4, TIM_CHANNEL_3, 0.0f, false},  {PWM_TIM5, TIM_CHANNEL_3, 0.0f, false},
    {PWM_TIM5, TIM_CHANNEL_2, 0.0f, false},  {PWM_TIM5, TIM_CHANNEL_1, 0.0f, false},
    {PWM_TIM10, TIM_CHANNEL_1, 0.0f, false},
};

static bool configured[PWM_TIMER_COUNT];

static uint32_t timerClock(pwm_timer_t timer) {
  uint32_t peripheralClock_Hz = onApb2[timer] ? HAL_RCC_GetPCLK2Freq() : HAL_RCC_GetPCLK1Freq();
  return peripheralClock_Hz == HAL_RCC_GetHCLKFreq() ? peripheralClock_Hz : peripheralClock_Hz * 2U;
}

/* 按 100% 占空比 / 浮点向上取整越界统一钳位到最大 ARR：
 * 即头文件注的"预留一个可表示 tick 的低电平"；NaN 与负值归 0。 */
static uint32_t clampCompare(pwm_timer_t timer, float value) {
  if (!(value > 0.0f))
    return 0U;
  const float cap = (float)maxPeriod[timer];
  if (value >= cap) {
    return maxPeriod[timer];
  } else {
    return (uint32_t)value;
  }
}

/* 按目标周期计数值整定 PSC/ARR，并按已记录占空比重算 CCR。
 * 每级分频可表示 (maxPeriod + 1) 个 tick（16 位定时器即 65536）。 */
static int calculateTicks(pwm_timer_t timer, uint64_t ticks, uint32_t *prescaler, uint32_t *reload) {
  if (!ticks)
    return -1;
  const uint64_t ticksPerPrescale = maxPeriod[timer] + 1U;
  const uint64_t prescale = (ticks + ticksPerPrescale - 1U) / ticksPerPrescale;
  if (!prescale || prescale > 65536U)
    return -1;
  uint64_t period = (ticks + prescale / 2U) / prescale;
  if (!period || period > ticksPerPrescale)
    return -1;
  *prescaler = (uint32_t)prescale - 1U;
  *reload = (uint32_t)(period - 1U);
  return 0;
}

static void applyTicks(pwm_timer_t timer, uint32_t prescaler, uint32_t reload) {
  TIM_HandleTypeDef *handle = timers[timer];
  handle->Init.Prescaler = prescaler;
  handle->Init.Period = reload;
  handle->Instance->PSC = handle->Init.Prescaler;
  __HAL_TIM_SET_AUTORELOAD(handle, handle->Init.Period);
  for (unsigned i = 0; i < PWM_COUNT; ++i) {
    if (channels[i].timer == timer) {
      __HAL_TIM_SET_COMPARE(handle, channels[i].channel,
                            clampCompare(timer, channels[i].duty * (float)((uint64_t)reload + 1U)));
    }
  }
  handle->Instance->EGR = TIM_EGR_UG;
  __HAL_TIM_CLEAR_FLAG(handle, TIM_FLAG_UPDATE);
  configured[timer] = true;
}

static int timerIdle(pwm_timer_t timer) {
  for (unsigned i = 0; i < PWM_COUNT; ++i) {
    if (channels[i].timer == timer && channels[i].started)
      return 0;
  }
  return 1;
}

void pwm_init(void) {
  configured[PWM_TIM3] = configured[PWM_TIM4] = configured[PWM_TIM5] = configured[PWM_TIM10] = true;
  for (unsigned i = 0; i < PWM_COUNT; ++i) {
    __HAL_TIM_SET_COMPARE(timers[channels[i].timer], channels[i].channel, 0);
  }
}

int pwm_start(pwm_t channel) {
  if ((unsigned)channel >= PWM_COUNT || !configured[channels[channel].timer])
    panic("PWM fatal error");
  vTaskSuspendAll();
  HAL_StatusTypeDef status = HAL_TIM_PWM_Start(timers[channels[channel].timer], channels[channel].channel);
  if (status == HAL_OK) {
    channels[channel].started = true;
  }
  (void)xTaskResumeAll();
  return status == HAL_OK ? 0 : -1;
}

int pwm_stop(pwm_t channel) {
  if ((unsigned)channel >= PWM_COUNT)
    panic("PWM fatal error");
  vTaskSuspendAll();
  HAL_StatusTypeDef status = HAL_TIM_PWM_Stop(timers[channels[channel].timer], channels[channel].channel);
  if (status == HAL_OK) {
    channels[channel].started = false;
  }
  (void)xTaskResumeAll();
  return status == HAL_OK ? 0 : -1;
}

void pwm_setDuty(pwm_t channel, float duty) {
  if ((unsigned)channel >= PWM_COUNT)
    panic("PWM fatal error");
  if (duty < 0.0f || duty > 1.0f)
    panic("PWM fatal error");
  if (!configured[channels[channel].timer])
    panic("PWM fatal error");

  vTaskSuspendAll();
  pwm_timer_t timer = channels[channel].timer;
  TIM_HandleTypeDef *handle = timers[timer];
  uint64_t period = (uint64_t)__HAL_TIM_GET_AUTORELOAD(handle) + 1U;
  channels[channel].duty = duty;
  __HAL_TIM_SET_COMPARE(handle, channels[channel].channel, clampCompare(timer, duty * (float)period));
  (void)xTaskResumeAll();
}

void pwm_setPulseUs(pwm_t channel, uint32_t pulse_us) {
  if ((unsigned)channel >= PWM_COUNT || !configured[channels[channel].timer])
    panic("PWM fatal error");

  vTaskSuspendAll();
  pwm_timer_t timer = channels[channel].timer;
  TIM_HandleTypeDef *handle = timers[timer];
  uint64_t period = (uint64_t)__HAL_TIM_GET_AUTORELOAD(handle) + 1U;
  /* 整数定标：ticks = round(pulse_us × clock_Hz / (1e6 × (PSC+1)))，替代双精度软浮点。 */
  uint64_t denominator = (uint64_t)1000000U * ((uint64_t)handle->Instance->PSC + 1U);
  uint64_t ticks = ((uint64_t)pulse_us * (uint64_t)timerClock(timer) + denominator / 2U) / denominator;
  if (ticks > period) {
    panic("PWM fatal error");
  }
  channels[channel].duty = (float)ticks / (float)period;
  __HAL_TIM_SET_COMPARE(handle, channels[channel].channel, clampCompare(timer, (float)ticks));
  (void)xTaskResumeAll();
}

void pwm_setPeriod(pwm_t channel, uint32_t period_us) {
  if ((unsigned)channel >= PWM_COUNT || !period_us)
    panic("PWM fatal error");

  pwm_timer_t timer = channels[channel].timer;
  uint64_t ticks = ((uint64_t)timerClock(timer) * period_us + 500000U) / 1000000U;
  uint32_t prescaler, reload;
  if (calculateTicks(timer, ticks, &prescaler, &reload) != 0)
    panic("PWM fatal error");
  vTaskSuspendAll();
  if (!timerIdle(timer))
    panic("PWM fatal error");
  applyTicks(timer, prescaler, reload);
  (void)xTaskResumeAll();
}

void pwm_setFrequency(pwm_t channel, uint32_t frequency_Hz) {
  if ((unsigned)channel >= PWM_COUNT || !frequency_Hz)
    panic("PWM fatal error");

  pwm_timer_t timer = channels[channel].timer;
  uint32_t clock_Hz = timerClock(timer);
  if (frequency_Hz > clock_Hz)
    panic("PWM fatal error");

  uint64_t ticks = ((uint64_t)clock_Hz + frequency_Hz / 2U) / frequency_Hz;
  uint32_t prescaler, reload;
  if (calculateTicks(timer, ticks, &prescaler, &reload) != 0)
    panic("PWM fatal error");
  vTaskSuspendAll();
  if (!timerIdle(timer))
    panic("PWM fatal error");
  applyTicks(timer, prescaler, reload);
  (void)xTaskResumeAll();
}
