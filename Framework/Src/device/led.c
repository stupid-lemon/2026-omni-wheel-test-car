#include "device/led.h"

#include "FreeRTOS.h"
#include "task.h"

#include "bsp/pwm.h"
#include "core/panic.h"

static int started;

static int stop(void) {
  started = 0;
  pwm_setDuty(PWM_LED_R, 0.0f);
  pwm_setDuty(PWM_LED_G, 0.0f);
  pwm_setDuty(PWM_LED_B, 0.0f);
  int success = 1;
  if (pwm_stop(PWM_LED_R) != 0) {
    success = 0;
  }
  if (pwm_stop(PWM_LED_G) != 0) {
    success = 0;
  }
  if (pwm_stop(PWM_LED_B) != 0) {
    success = 0;
  }
  return success;
}

static void applyColor(uint8_t red, uint8_t green, uint8_t blue, float brightness) {
  if (brightness == 0.0f || (red == 0U && green == 0U && blue == 0U)) {
    (void)stop();
    return;
  }
  if (!started && !stop())
    return;

  /* 先设置各通道占空比，再启动尚未运行的输出。 */
  pwm_setDuty(PWM_LED_R, ((float)red / 255.0f) * brightness);
  pwm_setDuty(PWM_LED_G, ((float)green / 255.0f) * brightness);
  pwm_setDuty(PWM_LED_B, ((float)blue / 255.0f) * brightness);
  if (started)
    return;
  int status = pwm_start(PWM_LED_R);
  if (status == 0) {
    status = pwm_start(PWM_LED_G);
  }
  if (status == 0) {
    status = pwm_start(PWM_LED_B);
  }
  if (status != 0) {
    (void)stop();
    return;
  }
  started = 1;
}

void led_setColor(uint8_t red, uint8_t green, uint8_t blue, float brightness) {
  if (brightness < 0.0f || brightness > 1.0f)
    panic("LED brightness invalid");
  vTaskSuspendAll();
  applyColor(red, green, blue, brightness);
  (void)xTaskResumeAll();
}

void led_off(void) {
  vTaskSuspendAll();
  (void)stop();
  (void)xTaskResumeAll();
}
