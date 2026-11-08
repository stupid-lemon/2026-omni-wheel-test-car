/**
 * @file algorithm/planner.h
 * @brief 一维梯形/三角形速度轨迹，调用方持有状态并串行访问。
 * @details 位置单位由调用方统一，时间单位为秒；无任务、设备绑定和动态内存。
 * 调用方保证浮点输入和状态为有限值，接口不检查 NaN/Inf。
 * 非法参数、无法用 float 表示的轨迹或不可分辨的时间增量在出错位置调用 panic。
 */
#ifndef RMCB_PLANNER_H_
#define RMCB_PLANNER_H_

#include <stdbool.h>

/** 默认运动限制。 */
typedef struct {
  float maxVelocity;     /**< 最大速度绝对值，位置单位/秒，须 > 0。 */
  float maxAcceleration; /**< 最大加速度绝对值，位置单位/秒平方，须 > 0。 */
} planner_config_t;

/** 终点边界条件；非零终点速度表示到达该位置时的速度。 */
typedef struct {
  float position;        /**< 目标位置。 */
  float velocity;        /**< 有符号终点速度，绝对值不得超过本目标速度上限。 */
  float maxVelocity;     /**< 本目标速度上限，0 使用默认值；不得为负。 */
  float maxAcceleration; /**< 本目标加速度上限，0 使用默认值；不得为负。 */
} planner_goal_t;

/** 位置与速度参考，不是设备测量。 */
typedef struct {
  float position; /**< 位置参考。 */
  float velocity; /**< 速度参考，位置单位/秒。 */
} planner_reference_t;

/** 先 create；字段由模块维护，不直接修改。内部时间与积分使用 double。 */
typedef struct {
  planner_config_t config;       /**< 默认限制。 */
  planner_reference_t reference; /**< 当前参考。 */
  planner_goal_t goal;           /**< 当前终点边界条件。 */
  double startPosition;          /**< 当前轨迹起点。 */
  double startVelocity;          /**< 当前轨迹起始速度。 */
  double duration[4];            /**< 最多四段：初始超速制动及加速、匀速、减速。 */
  double acceleration[4];        /**< 每段恒定加速度。 */
  double elapsed;                /**< 当前轨迹已推进的秒数。 */
  double total;                  /**< 当前轨迹总秒数。 */
  unsigned count;                /**< 有效段数。 */
  bool hasGoal;                  /**< reset 后为 false，setGoal 后为 true。 */
} planner_t;

/** 复制配置并设置初始参考，无目标；允许初始速度超过默认上限。
 * @param state 非 NULL 输出状态。
 * @param config 非 NULL 默认限制。
 * @param position 初始位置。
 * @param velocity 初始速度。
 */
void planner_create(planner_t *state, const planner_config_t *config, float position, float velocity);

/** 保留默认限制，取消目标并重设参考；无目标时 step 保持参考不动。
 * @param state 已创建状态。
 * @param position 新位置。
 * @param velocity 新速度；允许超速，后续 setGoal 首先规划限加速度制动。
 */
void planner_reset(planner_t *state, float position, float velocity);

/** 从当前参考重新规划，不修改当前参考；零时长目标立即到达。
 * 支持正反向、三角形曲线、非零终点速度；制动距离不足时允许越过目标后返回。
 * 当前超速时先减速至本目标上限，此前速度允许超过上限，加速度仍受限。
 * @param state 已创建状态。
 * @param goal 非 NULL 目标；完整替换上次目标及其限制。
 */
void planner_setGoal(planner_t *state, const planner_goal_t *goal);

/** 按时间解析推进，可跨越多个阶段；到达后固定输出目标位置和终点速度，不继续外推。
 * 非零终点速度的后续运动由调用方设置下一个目标。
 * @param state 已创建状态。
 * @param dt 秒，有限且 > 0。
 * @return 更新后的位置与速度参考。
 */
planner_reference_t planner_step(planner_t *state, float dt);

/** @param state 已创建状态，非 NULL。
 * @return 当前参考，不推进时间。
 */
planner_reference_t planner_getReference(const planner_t *state);

/** @param state 已创建状态；NULL 返回 false。
 * @return 存在目标且规划时间已走完返回 true；不表示设备实际到达。
 */
bool planner_isReached(const planner_t *state);

#endif
