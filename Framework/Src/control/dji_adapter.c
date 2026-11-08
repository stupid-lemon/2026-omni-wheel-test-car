#include "control/dji_adapter.h"

#include "FreeRTOS.h"
#include "task.h"

#include "debug/log.h"
#include "motor/dji.h"

static bool readFresh(motor_dji_t *motor, motor_dji_measure_t *out) {
  if (!motor_dji_read(motor, out))
    return false;
  else
    return (uint32_t)(xTaskGetTickCount() - out->receivedAtMs) < CONTROLLER_DJI_FEEDBACK_MAX_AGE_MS;
}

int controller_dji_pullPosition(void *from, const controller_cycle_t *cycle, float *input) {
  if (!from || !cycle || !input)
    debug_panic("CONTROLLER_DJI invalid pull argument");
  motor_dji_measure_t measure;
  if (!readFresh(from, &measure))
    return -1;
  *input = measure.position;
  return 0;
}

int controller_dji_pullVelocity(void *from, const controller_cycle_t *cycle, float *input) {
  if (!from || !cycle || !input)
    debug_panic("CONTROLLER_DJI invalid pull argument");
  motor_dji_measure_t measure;
  if (!readFresh(from, &measure))
    return -1;
  *input = measure.velocity;
  return 0;
}

int controller_dji_pushCurrent(void *to, const controller_cycle_t *cycle, float output) {
  if (!to || !cycle)
    debug_panic("CONTROLLER_DJI invalid push argument");
  return motor_dji_submitUntil(to, output, xTaskGetTickCount() + CONTROLLER_DJI_COMMAND_LIFETIME_MS);
}
