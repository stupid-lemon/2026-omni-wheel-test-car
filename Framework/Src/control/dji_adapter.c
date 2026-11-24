#include "control/dji_adapter.h"

#include "debug/panic.h"
#include "motor/dji.h"

int controller_dji_pullPosition_deg(void *context, float dt_s, float *output) {
  (void)dt_s;
  if (!context || !output)
    debug_panic("CONTROLLER_DJI invalid pull argument");
  return motor_dji_getPosition_deg(context, output) ? 0 : -1;
}

int controller_dji_pullPosition_rad(void *context, float dt_s, float *output) {
  (void)dt_s;
  if (!context || !output)
    debug_panic("CONTROLLER_DJI invalid pull argument");
  return motor_dji_getPosition_rad(context, output) ? 0 : -1;
}

int controller_dji_pullVelocity_deg_s(void *context, float dt_s, float *output) {
  (void)dt_s;
  if (!context || !output)
    debug_panic("CONTROLLER_DJI invalid pull argument");
  return motor_dji_getVelocity_deg_s(context, output) ? 0 : -1;
}

int controller_dji_pullVelocity_rad_s(void *context, float dt_s, float *output) {
  (void)dt_s;
  if (!context || !output)
    debug_panic("CONTROLLER_DJI invalid pull argument");
  return motor_dji_getVelocity_rad_s(context, output) ? 0 : -1;
}

int controller_dji_pullVelocity_rpm(void *context, float dt_s, float *output) {
  (void)dt_s;
  if (!context || !output)
    debug_panic("CONTROLLER_DJI invalid pull argument");
  return motor_dji_getVelocity_rpm(context, output) ? 0 : -1;
}

int controller_dji_pushCurrent(void *context, float dt_s, float current_A) {
  (void)dt_s;
  if (!context)
    debug_panic("CONTROLLER_DJI invalid push argument");
  motor_dji_setCurrent(context, current_A);
  return 0;
}

int controller_dji_stop(void *context) {
  if (!context)
    debug_panic("CONTROLLER_DJI invalid stop argument");
  motor_dji_stop(context);
  return 0;
}

int controller_dji_reset(void *context) {
  if (!context)
    debug_panic("CONTROLLER_DJI invalid reset argument");
  return motor_dji_reset(context) ? 0 : -1;
}
