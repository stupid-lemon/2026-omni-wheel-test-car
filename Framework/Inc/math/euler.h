/**
 * @file math/euler.h
 * @brief ZYX 欧拉角类型。
 */

#ifndef RMCB_EULER_H_
#define RMCB_EULER_H_

/** 右手系 ZYX 欧拉角，Rz(yaw) Ry(pitch) Rx(roll)，单位 rad；角度范围由使用接口约定。 */
typedef struct {
  float roll;  /**< 横滚角。 */
  float pitch; /**< 俯仰角。 */
  float yaw;   /**< 航向角。 */
} euler_t;

#endif /* RMCB_EULER_H_ */
