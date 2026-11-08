#include "device/led.h"

#include "core/panic.h"
#include "bsp/pwm.h"

static bool started;

bool led_off(void) {
  started = false;
  pwm_setDuty(PWM_LED_R, 0.0f);
  pwm_setDuty(PWM_LED_G, 0.0f);
  pwm_setDuty(PWM_LED_B, 0.0f);
  bool success = true;
  if (pwm_stop(PWM_LED_R) != 0) {
    success = false;
  }
  if (pwm_stop(PWM_LED_G) != 0) {
    success = false;
  }
  if (pwm_stop(PWM_LED_B) != 0) {
    success = false;
  }
  return success;
}

int led_setColor(uint8_t red, uint8_t green, uint8_t blue, float brightness) {
  if (brightness < 0.0f || brightness > 1.0f)
    panic("LED brightness invalid");
  if (brightness == 0.0f || (red == 0U && green == 0U && blue == 0U))
    return led_off() ? 0 : -1;
  if (!started && !led_off())
    return -1;

  /* 先设置各通道占空比，再启动尚未运行的输出。 */
  pwm_setDuty(PWM_LED_R, ((float)red / 255.0f) * brightness);
  pwm_setDuty(PWM_LED_G, ((float)green / 255.0f) * brightness);
  pwm_setDuty(PWM_LED_B, ((float)blue / 255.0f) * brightness);
  if (started)
    return 0;
  int status = pwm_start(PWM_LED_R);
  if (status == 0) {
    status = pwm_start(PWM_LED_G);
  }
  if (status == 0) {
    status = pwm_start(PWM_LED_B);
  }
  if (status != 0) {
    (void)led_off();
    return -1;
  }
  started = true;
  return 0;
}
