#include "control/pid_adapter.h"

#include "algorithm/pid.h"
#include "debug/log.h"

int controller_pid_update(void *context, const controller_cycle_t *cycle, float reference, float input, float *output) {
  if (!context || !cycle || !output)
    debug_panic("CONTROLLER_PID invalid callback argument");
  *output = pid_step(context, reference, input, cycle->dt_s);
  return 0;
}

int controller_pid_reset(void *context) {
  pid_reset(context, 0.0f);
  return 0;
}
