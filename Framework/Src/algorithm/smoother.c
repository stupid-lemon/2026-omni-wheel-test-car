#include "algorithm/smoother.h"

#include <stddef.h>

#include "core/panic.h"

void smoother_create(smoother_t *state, float tau_s) {
  if (!state || tau_s < 0.0f)
    panic("smoother invalid create");
  *state = (smoother_t){.tau = tau_s};
}

float smoother_step(smoother_t *state, float input, float dt_s) {
  if (!state || dt_s <= 0.0f || state->tau < 0.0f)
    panic("smoother invalid step");
  float value = input;
  if (state->initialized && state->tau > 0.0f) {
    float alpha;
    if (dt_s > state->tau) {
      alpha = 1.0f / (1.0f + state->tau / dt_s);
    } else {
      alpha = dt_s / state->tau / (1.0f + dt_s / state->tau);
    }
    value = (1.0f - alpha) * state->value + alpha * input;
  }
  state->value = value;
  state->initialized = true;
  return value;
}
