/**
 * @file math/vector.h
 * @brief 三维向量类型。
 */

#ifndef RMCB_VECTOR_H_
#define RMCB_VECTOR_H_

/** 右手坐标系三维向量；坐标系和单位由使用接口约定。 */
typedef struct {
  float x; /**< X 轴分量。 */
  float y; /**< Y 轴分量。 */
  float z; /**< Z 轴分量。 */
} vector_t;

#endif /* RMCB_VECTOR_H_ */
