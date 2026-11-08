#include "algorithm/planner.h"

#include <float.h>
#include <math.h>

#include "core/panic.h"

static bool isRepresentable(double value) { return fabs(value) <= FLT_MAX; }

static bool validProfile(const planner_t *state) {
  /* 检查各段端点和内部驻点的可表示性。 */
  double x = state->startPosition, v = state->startVelocity;
  double positionScale = fabs(x) + fabs(state->goal.position);
  double velocityScale = fabs(v) + fabs(state->goal.velocity);
  for (unsigned i = 0; i < state->count; ++i) {
    double time_s = state->duration[i], a = state->acceleration[i];
    if (a != 0.0) {
      double stopTime_s = -v / a;
      if (stopTime_s > 0.0 && stopTime_s < time_s && !isRepresentable(x + 0.5 * v * stopTime_s))
        return false;
    }
    double nextVelocity = v + a * time_s;
    double displacement = 0.5 * (v + nextVelocity) * time_s;
    positionScale += fabs(displacement);
    velocityScale += fabs(a * time_s);
    x += displacement;
    v = nextVelocity;
    if (!isRepresentable(x) || !isRepresentable(v))
      return false;
  }
  if (fabs(x - state->goal.position) > 128.0 * DBL_EPSILON * positionScale ||
      fabs(v - state->goal.velocity) > 128.0 * DBL_EPSILON * velocityScale)
    return false;
  else
    return state->total > 0.0 ||
           (state->reference.position == state->goal.position && state->reference.velocity == state->goal.velocity);
}

void planner_create(planner_t *state, const planner_config_t *config, float position, float velocity) {
  if (!state || !config)
    panic("planner invalid create");
  if (!(config->maxVelocity > 0.0f))
    panic("planner invalid create");
  if (!(config->maxAcceleration > 0.0f))
    panic("planner invalid create");
  planner_t result = {0};
  result.config = *config;
  result.reference = (planner_reference_t){position, velocity};
  *state = result;
}

void planner_reset(planner_t *state, float position, float velocity) {
  if (!state)
    panic("planner invalid reset");
  planner_create(state, &state->config, position, velocity);
}

/* 两种加速度符号分别求解加速/匀速/减速候选，选择总时间较短者。
 * peak^2 = sign*a*dx + (v0^2 + vf^2)/2，终段加速度与首段相反。 */
static bool calculateCandidate(double dx, double v0, double vf, double vmax, double a, double sign, double times_s[3],
                               double *total_s) {
  double square = sign * a * dx + 0.5 * (v0 * v0 + vf * vf);
  double tolerance = 32.0 * DBL_EPSILON * (fabs(a * dx) + v0 * v0 + vf * vf);
  if (square < -tolerance)
    return false;
  double peak = sign * sqrt(fmax(0.0, square));
  double cruise_s = 0.0;
  if (fabs(peak) > vmax) {
    peak = sign * vmax;
    double distance = (peak * peak - v0 * v0) / (2.0 * sign * a) + (peak * peak - vf * vf) / (2.0 * sign * a);
    cruise_s = (dx - distance) / peak;
  }
  times_s[0] = (peak - v0) / (sign * a);
  times_s[1] = cruise_s;
  times_s[2] = (peak - vf) / (sign * a);
  double timeTolerance_s = 64.0 * DBL_EPSILON * (fabs(v0) + fabs(vf) + fabs(peak)) / a;
  *total_s = 0.0;
  for (unsigned i = 0; i < 3; ++i) {
    if (times_s[i] < -timeTolerance_s)
      return false;
    times_s[i] = fmax(0.0, times_s[i]);
    *total_s += times_s[i];
  }
  return true;
}

void planner_setGoal(planner_t *state, const planner_goal_t *goal) {
  if (!state || !goal)
    panic("planner invalid goal");
  if (goal->maxVelocity < 0.0f || goal->maxAcceleration < 0.0f)
    panic("planner invalid goal");
  double vmax = goal->maxVelocity > 0.0f ? goal->maxVelocity : state->config.maxVelocity;
  double a = goal->maxAcceleration > 0.0f ? goal->maxAcceleration : state->config.maxAcceleration;
  double vf = goal->velocity;
  if (fabs(vf) > vmax)
    panic("planner goal velocity exceeds limit");
  /* 在临时轨迹中完成规划和校验，再发布到状态。 */
  planner_t result = *state;
  result.goal = *goal;
  result.startPosition = state->reference.position;
  result.startVelocity = state->reference.velocity;
  result.elapsed = result.total = 0.0;
  result.count = 0;
  double x = result.startPosition;
  double v = result.startVelocity;
  if (fabs(v) > vmax) {
    double acceleration = v > 0.0 ? -a : a;
    double endVelocity = copysign(vmax, v);
    double time_s = (endVelocity - v) / acceleration;
    result.duration[0] = time_s;
    result.acceleration[0] = acceleration;
    result.count = 1;
    result.total = time_s;
    x += 0.5 * (v + endVelocity) * time_s;
    v = endVelocity;
  }

  /* 比较两个加速度方向的候选轨迹。 */
  double bestTimes_s[3] = {0};
  double bestTotal_s = 0.0;
  double bestSign = 1.0;
  bool found = false;
  for (unsigned i = 0; i < 2; ++i) {
    double times_s[3], total_s;
    double sign = i == 0 ? 1.0 : -1.0;
    if (calculateCandidate((double)goal->position - x, v, vf, vmax, a, sign, times_s, &total_s) &&
        (!found || total_s < bestTotal_s)) {
      found = true;
      bestTotal_s = total_s;
      bestSign = sign;
      for (unsigned j = 0; j < 3; ++j) {
        bestTimes_s[j] = times_s[j];
      }
    }
  }
  if (!found)
    panic("planner no valid candidate");
  for (unsigned i = 0; i < 3; ++i) {
    result.duration[result.count] = bestTimes_s[i];
    if (i == 1) {
      result.acceleration[result.count++] = 0.0;
    } else if (i == 0) {
      result.acceleration[result.count++] = bestSign * a;
    } else {
      result.acceleration[result.count++] = -bestSign * a;
    }
  }

  result.total += bestTotal_s;
  if (!validProfile(&result))
    panic("planner invalid profile");
  result.hasGoal = true;
  *state = result;
}

planner_reference_t planner_step(planner_t *state, float dt_s) {
  if (!state || dt_s <= 0.0f)
    panic("planner invalid step");
  planner_reference_t reference = state->reference;
  double elapsed_s = state->elapsed;
  if (state->hasGoal) {
    elapsed_s = fmin(state->total, elapsed_s + (double)dt_s);
    if (state->elapsed < state->total && elapsed_s <= state->elapsed)
      panic("planner time increment is not representable");
    if (elapsed_s >= state->total) {
      reference = (planner_reference_t){state->goal.position, state->goal.velocity};
    } else {
      double remaining_s = elapsed_s;
      double x = state->startPosition, v = state->startVelocity;
      for (unsigned i = 0; i < state->count; ++i) {
        double time_s = fmin(remaining_s, state->duration[i]);
        double nextVelocity = v + state->acceleration[i] * time_s;
        x += 0.5 * (v + nextVelocity) * time_s;
        v = nextVelocity;
        remaining_s -= time_s;
        if (remaining_s <= 0.0)
          break;
      }
      if (!isRepresentable(x) || !isRepresentable(v))
        panic("planner reference is not representable");
      reference = (planner_reference_t){(float)x, (float)v};
    }
  }
  state->elapsed = elapsed_s;
  state->reference = reference;
  return reference;
}

planner_reference_t planner_getReference(const planner_t *state) {
  if (!state)
    panic("planner invalid reference query");
  return state->reference;
}

bool planner_isReached(const planner_t *state) { return state && state->hasGoal && state->elapsed >= state->total; }
