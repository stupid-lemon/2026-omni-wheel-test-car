#include "device/buzzer.h"

#include "core/panic.h"
#include "bsp/pwm.h"

bool buzzer_stop(void) {
  pwm_setDuty(PWM_BUZZER, 0.0f);
  return pwm_stop(PWM_BUZZER) == 0;
}

int buzzer_setTone(uint32_t frequency_Hz, float duty) {
  if (!frequency_Hz)
    panic("Buzzer tone invalid");
  if (duty < 0.0f || duty > 1.0f)
    panic("Buzzer tone invalid");
  if (!buzzer_stop())
    return -1;
  if (duty == 0.0f)
    return 0;
  pwm_setFrequency(PWM_BUZZER, frequency_Hz);
  pwm_setDuty(PWM_BUZZER, duty);
  if (pwm_start(PWM_BUZZER) != 0) {
    (void)buzzer_stop();
    return -1;
  }
  return 0;
}
