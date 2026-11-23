#include "algorithm/math_type.h"

#include <math.h>

#include "core/panic.h"

static float getMaxComponent(const quaternion_t *q) {
  return fmaxf(fmaxf(fabsf(q->w), fabsf(q->x)), fmaxf(fabsf(q->y), fabsf(q->z)));
}

quaternion_t quaternion_identity(void) {
  const quaternion_t q = {1.0f, 0.0f, 0.0f, 0.0f};
  return q;
}

quaternion_t quaternion_normalize(const quaternion_t *q) {
  if (!q)
    panic("quaternion invalid normalize");
  float scale = getMaxComponent(q);
  if (scale == 0.0f)
    panic("quaternion zero norm");
  quaternion_t result = {q->w / scale, q->x / scale, q->y / scale, q->z / scale};
  float norm = sqrtf(result.w * result.w + result.x * result.x + result.y * result.y + result.z * result.z);
  result.w /= norm;
  result.x /= norm;
  result.y /= norm;
  result.z /= norm;
  return result;
}

quaternion_t quaternion_multiply(const quaternion_t *a, const quaternion_t *b) {
  if (!a || !b)
    panic("quaternion invalid multiply");
  quaternion_t result = {
      a->w * b->w - a->x * b->x - a->y * b->y - a->z * b->z,
      a->w * b->x + a->x * b->w + a->y * b->z - a->z * b->y,
      a->w * b->y - a->x * b->z + a->y * b->w + a->z * b->x,
      a->w * b->z + a->x * b->y - a->y * b->x + a->z * b->w,
  };
  return result;
}

quaternion_t quaternion_conjugate(const quaternion_t *q) {
  if (!q)
    panic("quaternion invalid conjugate");
  quaternion_t result = {q->w, -q->x, -q->y, -q->z};
  return result;
}

quaternion_t quaternion_inverse(const quaternion_t *q) {
  if (!q)
    panic("quaternion invalid inverse");
  float scale = getMaxComponent(q);
  if (scale == 0.0f)
    panic("quaternion zero inverse norm");
  quaternion_t result = {q->w / scale, q->x / scale, q->y / scale, q->z / scale};
  float normSquared = result.w * result.w + result.x * result.x + result.y * result.y + result.z * result.z;
  result.w = (result.w / normSquared) / scale;
  result.x = (-result.x / normSquared) / scale;
  result.y = (-result.y / normSquared) / scale;
  result.z = (-result.z / normSquared) / scale;
  return result;
}

quaternion_t quaternion_fromAxisAngle(const float axis[3], float angle_rad) {
  if (!axis)
    panic("quaternion invalid axis");
  quaternion_t vector = {0.0f, axis[0], axis[1], axis[2]};
  vector = quaternion_normalize(&vector);
  float sine = sinf(angle_rad * 0.5f);
  quaternion_t result = {cosf(angle_rad * 0.5f), vector.x * sine, vector.y * sine, vector.z * sine};
  return quaternion_normalize(&result);
}

quaternion_t quaternion_fromEuler(float roll_rad, float pitch_rad, float yaw_rad) {
  float cr = cosf(roll_rad * 0.5f), sr = sinf(roll_rad * 0.5f);
  float cp = cosf(pitch_rad * 0.5f), sp = sinf(pitch_rad * 0.5f);
  float cy = cosf(yaw_rad * 0.5f), sy = sinf(yaw_rad * 0.5f);
  quaternion_t result = {
      cr * cp * cy + sr * sp * sy,
      sr * cp * cy - cr * sp * sy,
      cr * sp * cy + sr * cp * sy,
      cr * cp * sy - sr * sp * cy,
  };
  return quaternion_normalize(&result);
}

euler_t quaternion_toEuler(const quaternion_t *q) {
  if (!q)
    panic("quaternion invalid Euler conversion");
  /* 双精度齐次矩阵避免近奇异点处的单精度消减误差，无需先归一化四元数。 */
  double w = q->w, x = q->x, y = q->y, z = q->z;
  double ww = w * w, xx = x * x, yy = y * y, zz = z * z;
  double normSquared = ww + xx + yy + zz;
  if (normSquared == 0.0)
    panic("quaternion zero Euler norm");
  double r00 = ww + xx - yy - zz;
  double r10 = 2.0 * (x * y + w * z);
  double r20 = 2.0 * (x * z - w * y);
  double r11 = ww - xx + yy - zz;
  double r12 = 2.0 * (y * z - w * x);
  double r21 = 2.0 * (y * z + w * x);
  double r22 = ww - xx - yy + zz;
  double horizontal = hypot(r00, r10);
  euler_t result = {
      .roll = (float)(horizontal > 1e-6 * normSquared ? atan2(r21, r22) : atan2(-r12, r11)),
      .pitch = (float)atan2(-r20, horizontal),
      .yaw = (float)(horizontal > 1e-6 * normSquared ? atan2(r10, r00) : 0.0),
  };
  return result;
}

vector_t quaternion_rotateVector(const quaternion_t *q, const float vector[3]) {
  if (!vector)
    panic("quaternion invalid vector");
  quaternion_t unit = quaternion_normalize(q);
  float tx = 2.0f * (unit.y * vector[2] - unit.z * vector[1]);
  float ty = 2.0f * (unit.z * vector[0] - unit.x * vector[2]);
  float tz = 2.0f * (unit.x * vector[1] - unit.y * vector[0]);
  vector_t result = {
      vector[0] + unit.w * tx + unit.y * tz - unit.z * ty,
      vector[1] + unit.w * ty + unit.z * tx - unit.x * tz,
      vector[2] + unit.w * tz + unit.x * ty - unit.y * tx,
  };
  return result;
}
