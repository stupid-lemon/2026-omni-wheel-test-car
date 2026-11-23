/**
 * @file algorithm/attitude.h
 * @brief 六轴姿态解算接口。
 * @details 调用方保证浮点输入、状态及计算结果有限。契约违例在出错位置调用 panic。
 */

#ifndef RMCB_ATTITUDE_H_
#define RMCB_ATTITUDE_H_

#include "algorithm/math_type.h"

/** 六轴 Mahony 解算状态；由调用方持有，同一实例须串行使用。
 * 字段由模块维护；仅 kp/ki 可在两次调用之间改为非负值。
 */
typedef struct {
  quaternion_t orientation; /**< 机体系到参考系，标量在前 */
  float integral[3];        /**< 陀螺仪积分修正，rad/s */
  float kp;                 /**< 加速度方向误差的比例增益，>= 0 */
  float ki;                 /**< 加速度方向误差的积分增益，>= 0 */
} attitude_t;

/**
 * 创建并清除积分修正；非空 initial 自动归一化。
 * @param[out] state 解算状态，非空。
 * @param[in] initial 非零初始姿态；NULL 使用单位四元数。
 * @param[in] kp 非负的比例增益。
 * @param[in] ki 非负的积分增益。
 * @note 空状态指针、负增益或零初始四元数在出错位置调用 panic。
 */
void attitude_create(attitude_t *state, const quaternion_t *initial, float kp, float ki);

/**
 * 更新一次；两向量使用同一右手机体系，静止水平时比力 Z 为正，安装变换由调用方完成。
 * 加速度非零时以其方向修正倾角；缺失时传入零向量，保留已有积分修正并继续积分角速度。
 * ki 为 0 时每步清除积分修正，包括加速度缺失时。线加速度会影响倾角估计。
 * 以本步修正角速度在采样区间内恒定为假设，通过旋转增量四元数推进姿态。
 * 无磁场或其他航向参考，yaw 不可观测且会漂移。零偏校准、采样节拍由调用方负责。
 * @param[in,out] state 已创建的解算状态，非空。
 * @param[in] gyro 机体系角速度三轴向量，rad/s，非空。
 * @param[in] accel 机体系比力三轴向量，m/s²，非空。
 * @param[in] dt 样本间隔，秒，必须大于 0。
 * @return 更新后的单位姿态四元数，同时保存在 state 中。
 * @note 空指针、非正时间间隔、负增益或零状态四元数在出错位置调用 panic。
 */
quaternion_t attitude_step(attitude_t *state, const float gyro[3], const float accel[3], float dt);

#endif /* RMCB_ATTITUDE_H_ */
