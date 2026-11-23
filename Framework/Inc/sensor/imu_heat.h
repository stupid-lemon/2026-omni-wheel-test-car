/** @file sensor/imu_heat.h
 * @brief BMI088 温控状态与温度快照。
 * 温控故障锁定至复位，后续成功读取温度只恢复温度查询，不解除加热故障。
 * 预热占空比为 100%，PID 控温上限为 50%；故障关断先清零占空比再停止 PWM，响应依赖任务调度和温度更新。
 * TIM10 调试冻结不保证关断加热，停核前必须明确关闭输出。
 */
#ifndef RMCB_IMU_HEAT_H_
#define RMCB_IMU_HEAT_H_

/** 任务上下文读取温度快照（°C），out 必须非空。最近一次采样成功且不超过 3 s 时返回 0；
 * 尚无样本、读取失败或过期返回 -1，保留输出。 */
int imu_heat_getTemperature(float *out);

/** 读取最近 3 s 内的稳温读数（°C）；0 成功，-1 未稳温或读数无效，失败保留输出。 */
int imu_heat_getStableTemperature(float *out);
/** 1 已稳温，0 正在预热或调节，-1 已关闭或故障锁停。 */
int imu_heat_status(void);

/** 校准温稳区间的下限和上限，单位 °C，含端点。 */
#define IMU_HEAT_STABLE_MIN 47.0f
#define IMU_HEAT_STABLE_MAX 48.0f

/** BMI088 初始化后调用一次，创建常驻温控任务，负责测温、PID 与 PWM 更新。 */
void imu_heat_strat(void);
/** 关断加热输出；已关断时保留现有故障状态。 */
void imu_heat_stop(void);
#endif /* RMCB_IMU_HEAT_H_ */
