#include "control/dji_adapter.h"

#include "debug/log.h"
#include "motor/dji.h"

int controller_dji_pullPosition(void *from, const controller_cycle_t *cycle, float *input) {
  if (!from || !cycle || !input)
    debug_panic("CONTROLLER_DJI invalid pull argument");
  motor_dji_measure_t measure;
  if (!motor_dji_getMeasure(from, &measure))
    return -1;
  *input = measure.position;
  return 0;
}

int controller_dji_pullVelocity(void *from, const controller_cycle_t *cycle, float *input) {
  if (!from || !cycle || !input)
    debug_panic("CONTROLLER_DJI invalid pull argument");
  motor_dji_measure_t measure;
  if (!motor_dji_getMeasure(from, &measure))
    return -1;
  *input = measure.velocity;
  return 0;
}

int controller_dji_pushCurrent(void *to, const controller_cycle_t *cycle, float output) {
  if (!to || !cycle)
    debug_panic("CONTROLLER_DJI invalid push argument");
  motor_dji_setCurrent(to, output);
  return 0;
}
