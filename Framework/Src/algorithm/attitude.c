#include "algorithm/attitude.h"

#include <math.h>

#include "core/panic.h"

void attitude_create(attitude_t *state, const quaternion_t *initial, float kp, float ki) {
  if (!state || kp < 0.0f || ki < 0.0f)
    panic("attitude invalid create");

  *state = (attitude_t){
      .orientation = initial ? quaternion_normalize(initial) : quaternion_identity(),
      .kp = kp,
      .ki = ki,
  };
}

quaternion_t attitude_step(attitude_t *state, const float gyro[3], const float accel[3], float dt_s) {
  if (!state || !gyro || !accel)
    panic("attitude invalid step");
  if (dt_s <= 0.0f || state->kp < 0.0f || state->ki < 0.0f)
    panic("attitude invalid step");

  quaternion_t q = quaternion_normalize(&state->orientation);
  if (state->ki == 0.0f) {
    for (unsigned i = 0; i < 3; ++i) {
      state->integral[i] = 0.0f;
    }
  }

  /* 利用加速度方向修正角速度；无有效加速度时保留积分修正。 */
  float omega_rad_s[3] = {gyro[0], gyro[1], gyro[2]};
  float magnitude = hypotf(hypotf(accel[0], accel[1]), accel[2]);
  if (magnitude > 0.0f) {
    float ax = accel[0] / magnitude, ay = accel[1] / magnitude, az = accel[2] / magnitude;
    /* 参考系 +Z 经逆旋转到机体系；实测方向叉乘预测方向。 */
    float gx = 2.0f * (q.x * q.z - q.w * q.y);
    float gy = 2.0f * (q.y * q.z + q.w * q.x);
    float gz = 1.0f - 2.0f * (q.x * q.x + q.y * q.y);
    float error[3] = {ay * gz - az * gy, az * gx - ax * gz, ax * gy - ay * gx};
    for (unsigned i = 0; i < 3; ++i) {
      if (state->ki > 0.0f) {
        state->integral[i] += state->ki * error[i] * dt_s;
      }
      omega_rad_s[i] += state->kp * error[i] + state->integral[i];
    }
  } else {
    for (unsigned i = 0; i < 3; ++i) {
      omega_rad_s[i] += state->integral[i];
    }
  }

  /* 将修正后的角速度积分到当前姿态。 */
  quaternion_t delta = quaternion_identity();
  float speed_rad_s = hypotf(hypotf(omega_rad_s[0], omega_rad_s[1]), omega_rad_s[2]);
  if (speed_rad_s > 0.0f) {
    float halfAngle_rad = speed_rad_s * (dt_s * 0.5f);
    float sine = sinf(halfAngle_rad);
    delta = (quaternion_t){cosf(halfAngle_rad), (omega_rad_s[0] / speed_rad_s) * sine,
                           (omega_rad_s[1] / speed_rad_s) * sine, (omega_rad_s[2] / speed_rad_s) * sine};
  }
  quaternion_t next = quaternion_multiply(&q, &delta);
  state->orientation = quaternion_normalize(&next);
  return state->orientation;
}
