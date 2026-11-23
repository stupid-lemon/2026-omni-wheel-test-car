/**
 * @file algorithm/pid.h
 * @brief 位置式 PID 控制接口。
 * @details 调用方保证浮点输入、配置和状态均为有限值，接口不检查 NaN/Inf。
 * 创建后仅允许串行调整对象内的 kp、ki 和 kd；其余配置变更须重新创建。
 */

#ifndef RMCB_PID_H_
#define RMCB_PID_H_


/** PID 配置。增益须为有限值，可为负数。时间单位为秒。 */
typedef struct {
  float kp;        /**< 比例增益。 */
  float ki;        /**< 积分增益。 */
  float kd;        /**< 微分增益。 */
  float outputMin; /**< 输出下限，有限且小于 outputMax。 */
  float outputMax; /**< 输出上限，有限且大于 outputMin。 */
  struct {
    unsigned char enabled;  /**< 是否限制 I 项输出贡献。 */
    float min;     /**< I 项输出下限，启用时有效。 */
    float max;     /**< I 项输出上限，启用时有效且不小于 min。 */
  } integralLimit; /**< 积分限幅。 */
  struct {
    unsigned char enabled;       /**< 是否在误差绝对值达到 threshold 时暂停积分。 */
    float threshold;    /**< 分离阈值，与目标同单位；启用时有限且非负，0 表示始终暂停积分。 */
  } integralSeparation; /**< 积分分离。 */
  struct {
    unsigned char enabled;            /**< 1 对测量值求负差分，0 对误差求差分。 */
  } derivativeOnMeasurement; /**< 测量微分。 */
  struct {
    unsigned char enabled;     /**< 是否启用微分低通滤波。 */
    float tau;        /**< 一阶低通时间常数，秒；启用时有限且非负，0 表示直通。 */
  } derivativeFilter; /**< 微分滤波。 */
  struct {
    unsigned char enabled;    /**< 是否启用输出死区。 */
    float threshold; /**< 误差死区，与目标同单位；启用时有限且非负，输出范围须包含 0。 */
  } deadband;        /**< 输出死区。 */
} pid_config_t;

/** PID 状态；先创建，同一实例串行使用。历史由模块维护，积分初值通过 pid_reset 设置。 */
typedef struct {
  pid_config_t config;       /**< 创建时复制的配置。 */
  float integral;            /**< I 项输出贡献，已包含 ki */
  float previousError;       /**< 上次更新的目标值减测量值。 */
  float previousMeasurement; /**< 上次更新的测量值。 */
  float derivative;          /**< 滤波后的变化率，不包含 kd；关闭滤波时保存原始变化率 */
  unsigned char hasPrevious;          /**< 是否已有用于微分的历史样本。 */
} pid_t;

/** 复制配置并清除历史；积分从 0 开始，启用限幅时钳位到积分范围，未启用时忽略积分上下限。
 * 各优化关闭时忽略其参数。
 * @param[out] state PID 状态，非空。
 * @param[in] config 配置，必须非空；复制到 state。
 * @note 空指针或非法配置在出错位置调用 panic，不修改 state。
 */
void pid_create(pid_t *state, const pid_config_t *config);

/** 保留配置并清除历史，设置 I 项初值；启用积分限幅时钳位到积分范围，下次微分为 0。
 * @param[in,out] state 已创建的 PID 状态。
 * @param[in] integral I 项初值，有限且已包含 ki；传 0 表示从零开始。
 * @note 空指针在出错位置调用 panic。
 */
void pid_reset(pid_t *state, float integral);

/** 更新位置式 PID：error = target - measurement，I += ki*error*dt。
 * 默认微分为误差差分；启用测量微分时改用测量负差分，首次微分为 0。
 * 启用微分滤波且 tau > 0 时按 dt/(tau+dt) 低通变化率；tau=0 直通，滤波后的 D 项参与抗饱和。
 * 启用积分限幅时钳位原 I 和候选 I；同向饱和冻结积分，越界增量截到输出边界。
 * 允许反向积分脱离饱和；P/D 变化不回算 I，修改 ki 不缩放已有 I。
 * 启用积分分离时，误差绝对值达到分离阈值即暂停积分累加，保留已有 I 项；积分限幅仍生效。
 * 输出钳位到配置范围；启用死区且误差绝对值小于阈值时输出为 0，积分与微分历史仍照常更新。
 * 无前馈，模式和范围在创建后固定。
 * @param[in,out] state 已创建且由调用方串行访问的 PID 状态。
 * @param[in] target 有限的目标值。
 * @param[in] measurement 有限的测量值，与 target 单位相同。
 * @param[in] dt 更新间隔，秒；有限且大于 0，启用微分滤波时与其时间常数之和须有限。
 * @return 控制输出。
 * @note 空指针或非正时间间隔在出错位置调用 panic，不修改 state。
 */
float pid_step(pid_t *state, float target, float measurement, float dt);

#endif /* RMCB_PID_H_ */
