/**
 * @file math/quaternion.h
 * @brief Hamilton 四元数运算与旋转接口。
 * @details 调用方保证浮点输入和运算结果有限。指针必须非空。
 * normalize/inverse/rotateVector/toEuler 的输入四元数及 fromAxisAngle 的旋转轴必须非零。
 * 契约违例在出错位置调用 panic。
 * multiply/conjugate 不自动归一化；其余旋转接口自动归一化。
 */

#ifndef RMCB_QUATERNION_H_
#define RMCB_QUATERNION_H_

#include "math/euler.h"
#include "math/vector.h"

/**
 * Hamilton 四元数，标量在前 [w, x, y, z]；右手系主动旋转。
 * 单位四元数 q 表示局部坐标到参考坐标的旋转：v' = q [0,v] conjugate(q)。
 * multiply(a,b) 表示先旋转 b 再旋转 a；全部角度为弧度。
 * 无全局状态或动态分配；调用方管理存储与并发。
 */
typedef struct {
  float w; /**< 标量分量。 */
  float x; /**< X 轴虚部分量。 */
  float y; /**< Y 轴虚部分量。 */
  float z; /**< Z 轴虚部分量。 */
} quaternion_t;

/** 单位旋转。
 * @return 单位旋转四元数 [1, 0, 0, 0]。
 */
quaternion_t quaternion_identity(void);

/**
 * 归一化非零四元数。
 * @param[in] q 输入四元数。
 * @return 单位四元数。
 */
quaternion_t quaternion_normalize(const quaternion_t *q);
/** Hamilton 乘积，先旋转 b 再旋转 a；不归一化。
 * @param[in] a 左因子。
 * @param[in] b 右因子。
 * @return Hamilton 乘积。
 */
quaternion_t quaternion_multiply(const quaternion_t *a, const quaternion_t *b);
/** 共轭，不归一化。
 * @param[in] q 输入四元数。
 * @return 共轭四元数。
 */
quaternion_t quaternion_conjugate(const quaternion_t *q);
/** 求逆，拒绝零四元数。
 * @param[in] q 输入四元数。
 * @return 逆四元数。
 */
quaternion_t quaternion_inverse(const quaternion_t *q);

/** 由轴角生成单位四元数。
 * @param[in] axis 非零旋转轴三维向量，不必归一化。
 * @param[in] angle 右手旋转角，rad。
 * @return 单位四元数。
 */
quaternion_t quaternion_fromAxisAngle(const float axis[3], float angle);

/** 由 ZYX 欧拉角生成单位四元数：Rz(yaw) Ry(pitch) Rx(roll)。
 * @param[in] roll 横滚角，rad。
 * @param[in] pitch 俯仰角，rad。
 * @param[in] yaw 航向角，rad。
 * @return 单位四元数。
 */
quaternion_t quaternion_fromEuler(float roll, float pitch, float yaw);

/** 转换为 ZYX 欧拉角；归一化旋转矩阵的水平分量 <= 1e-6 时固定 yaw=0。
 * @param[in] q 非零输入四元数，不必归一化。
 * @return 欧拉角，rad；pitch 范围 [-pi/2, pi/2]。
 */
euler_t quaternion_toEuler(const quaternion_t *q);

/** 将局部向量旋转到参考系，拒绝零四元数。
 * @param[in] q 输入四元数，不必归一化。
 * @param[in] vector 局部三维向量。
 * @return 参考系三维向量，沿用输入向量的单位。
 */
vector_t quaternion_rotateVector(const quaternion_t *q, const float vector[3]);

#endif /* RMCB_QUATERNION_H_ */
