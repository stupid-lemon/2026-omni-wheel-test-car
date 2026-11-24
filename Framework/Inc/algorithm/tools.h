/**
 * @file algorithm/tools.h
 * @brief 标量数值工具。参数须为有限数，区间及阈值须满足各函数约定。
 */
#ifndef RMCB_ALGORITHM_TOOLS_H_
#define RMCB_ALGORITHM_TOOLS_H_

/** 限幅到 [minimum, maximum]，要求 minimum <= maximum。 */
static inline float clamp(float value, float minimum, float maximum) {
  if (value < minimum)
    return minimum;
  if (value > maximum)
    return maximum;
  return value;
}

/** 将 [minimum, maximum] 归一化到 [0, 1]，越界限幅。要求 minimum < maximum。 */
static inline float normalize(float value, float minimum, float maximum) {
  return (clamp(value, minimum, maximum) - minimum) / (maximum - minimum);
}

/** 将以 center 为中心、halfRange 为半行程的对称区间归一化到 [-1, 1]。
 * center 映射到 0，越界限幅。要求 halfRange > 0。
 */
static inline float normalizeSymmetric(float value, float center, float halfRange) {
  return clamp((value - center) / halfRange, -1.0f, 1.0f);
}

/** 线性映射区间，输入越界时外推。要求 inputMin < inputMax；输出区间可反向。 */
static inline float map(float value, float inputMin, float inputMax, float outputMin, float outputMax) {
  return outputMin + (value - inputMin) / (inputMax - inputMin) * (outputMax - outputMin);
}

/** |value| <= threshold 时返回 0，否则原样返回。要求 threshold >= 0。 */
static inline float deadband(float value, float threshold) {
  return value >= -threshold && value <= threshold ? 0.0f : value;
}

#endif /* RMCB_ALGORITHM_TOOLS_H_ */
