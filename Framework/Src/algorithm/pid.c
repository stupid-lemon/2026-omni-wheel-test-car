#include "algorithm/pid.h"

#include <math.h>

#include "core/panic.h"

static bool isValidConfig(const pid_config_t *config) {
  if (!config)
    return false;
  if (!(config->outputMin < config->outputMax))
    return false;
  if (config->derivativeFilter.enabled && !(config->derivativeFilter.tau >= 0.0f))
    return false;
  if (config->deadband.enabled) {
    if (!(config->deadband.threshold >= 0.0f))
      return false;
    if (!(config->outputMin <= 0.0f && config->outputMax >= 0.0f))
      return false;
  }
  if (config->integralSeparation.enabled && !(config->integralSeparation.threshold >= 0.0f))
    return false;
  if (config->integralLimit.enabled && !(config->integralLimit.min <= config->integralLimit.max))
    return false;
  else
    return true;
}

static float clamp(float value, float minimum, float maximum) {
  if (value < minimum)
    return minimum;
  if (value > maximum)
    return maximum;
  else
    return value;
}

void pid_create(pid_t *state, const pid_config_t *config) {
  if (!state || !isValidConfig(config))
    panic("pid invalid create");
  pid_t result = {0};
  result.config = *config;
  if (config->integralLimit.enabled) {
    result.integral = clamp(0.0f, config->integralLimit.min, config->integralLimit.max);
  }
  *state = result;
}

void pid_reset(pid_t *state, float integral) {
  if (!state)
    panic("pid invalid reset");
  if (state->config.integralLimit.enabled) {
    state->integral = clamp(integral, state->config.integralLimit.min, state->config.integralLimit.max);
  } else {
    state->integral = integral;
  }
  state->previousError = 0.0f;
  state->previousMeasurement = 0.0f;
  state->derivative = 0.0f;
  state->hasPrevious = false;
}

float pid_step(pid_t *state, float target, float measurement, float dt_s) {
  if (!state || dt_s <= 0.0f)
    panic("pid invalid step");

  /* 计算误差及微分项。 */
  float error = target - measurement;
  float derivative = 0.0f;
  if (state->hasPrevious) {
    if (state->config.derivativeOnMeasurement.enabled) {
      derivative = (state->previousMeasurement - measurement) / dt_s;
    } else {
      derivative = (error - state->previousError) / dt_s;
    }
  }
  if (state->hasPrevious && state->config.derivativeFilter.enabled && state->config.derivativeFilter.tau > 0.0f) {
    const float alpha = dt_s / (state->config.derivativeFilter.tau + dt_s);
    derivative = (1.0f - alpha) * state->derivative + alpha * derivative;
  }

  /* 积分限幅并在输出饱和时约束积分增长。 */
  float proportional = state->config.kp * error;
  float differentiated = state->config.kd * derivative;
  bool separated =
      state->config.integralSeparation.enabled && fabsf(error) >= state->config.integralSeparation.threshold;
  float increment = separated ? 0.0f : state->config.ki * error * dt_s;
  float previousIntegral = state->integral;
  if (state->config.integralLimit.enabled) {
    previousIntegral = clamp(previousIntegral, state->config.integralLimit.min, state->config.integralLimit.max);
  }
  float integral = previousIntegral + increment;
  if (state->config.integralLimit.enabled) {
    integral = clamp(integral, state->config.integralLimit.min, state->config.integralLimit.max);
  }

  float baseOutput = proportional + differentiated;
  float output = baseOutput + integral;
  if (output > state->config.outputMax && integral > previousIntegral) {
    float boundary = state->config.outputMax - baseOutput;
    integral = clamp(boundary, previousIntegral, integral);
  } else if (output < state->config.outputMin && integral < previousIntegral) {
    float boundary = state->config.outputMin - baseOutput;
    integral = clamp(boundary, integral, previousIntegral);
  }
  output = baseOutput + integral;

  /* 发布本轮状态后应用输出死区。 */
  state->integral = integral;
  state->previousError = error;
  state->previousMeasurement = measurement;
  state->derivative = derivative;
  state->hasPrevious = true;
  if (state->config.deadband.enabled && fabsf(error) < state->config.deadband.threshold)
    return 0.0f;
  else
    return clamp(output, state->config.outputMin, state->config.outputMax);
}
