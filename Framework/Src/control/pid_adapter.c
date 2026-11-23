#include "control/pid_adapter.h"

#include "algorithm/pid.h"
#include "debug/panic.h"

int controller_pid_update(void *context, float dt_s, float reference, float input, float *output) {
  if (!context || !output)
    debug_panic("CONTROLLER_PID invalid callback argument");
  *output = pid_step(context, reference, input, dt_s);
  return 0;
}

int controller_pid_reset(void *context) {
  pid_reset(context, 0.0f);
  return 0;
}
