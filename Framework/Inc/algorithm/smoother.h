/**
 * @file algorithm/smoother.h
 * @brief 一阶低通滤波接口。
 * @details 调用方保证浮点输入和状态均为有限值，接口不检查 NaN/Inf。
 */

#ifndef RMCB_SMOOTHER_H_
#define RMCB_SMOOTHER_H_
#include <stdbool.h>
/** 一阶低通状态，由调用方持有并串行更新。 */
typedef struct {
  float value;      /**< 最近一次滤波输出。 */
  float tau;        /**< 时间常数，秒；0 表示直通。 */
  bool initialized; /**< 是否已有有效输入。 */
} smoother_t;
/** 创建滤波器并清除输入历史。
 * @param[out] state 滤波状态，非空。
 * @param[in] tau 时间常数，秒；有限且非负，0 表示直通。
 * @note 空状态指针或负时间常数在出错位置调用 panic，不修改状态。
 */
void smoother_create(smoother_t *state, float tau);
/** 更新滤波器；首次输入直接作为输出，后续按 dt/(tau+dt) 滤波，tau 为 0 时直通。
 * @param[in,out] state 已创建的滤波状态。
 * @param[in] input 有限的当前输入值。
 * @param[in] dt 更新间隔，秒；有限且大于 0。
 * @return 滤波结果。
 * @note 空状态指针、非正时间间隔或负时间常数在出错位置调用 panic，不修改状态。
 */
float smoother_step(smoother_t *state, float input, float dt);
#endif
