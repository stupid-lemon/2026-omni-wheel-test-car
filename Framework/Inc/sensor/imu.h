/**
 * @file sensor/imu.h
 * @brief IMU 温控、校准与姿态快照接口。
 *
 * @details
 * 模块持有板载 IMU 的全局单例；imu_t 保存调用方读取的测量快照。
 * 初始化后调用方不得直接读取或重新初始化 BMI088；无停止/反初始化，重建参考姿态须复位系统。
 * 加热状态见 sensor/imu_heat.h。
 * 浮点数据不做有限性检查；温度和校准保留约定的范围检查。
 */

#ifndef RMCB_IMU_H_
#define RMCB_IMU_H_

#include "algorithm/math_type.h"

/** 机体坐标测量；默认安装旋转为单位旋转。orientation 为机体到启动参考系。 */
typedef struct {
  quaternion_t orientation; /**< 机体系到启动参考系的单位四元数。 */
  float accel[3];           /**< m/s²，未低通、未补偿线加速度 */
  float gyro[3];            /**< rad/s，已减传感器坐标零偏并变换到机体 */
  float roll;               /**< ZYX 欧拉横滚角，rad。 */
  float pitch;              /**< ZYX 欧拉俯仰角，rad。 */
  float yaw;                /**< ZYX 欧拉航向角，rad；无磁融合，会漂移。 */
  double totalYaw;          /**< rad，最短角差展开；奇异区暂停，离开后重建基准 */
} imu_t;
/**
 * 配置温控、BMI088 和加计滤波器后等待 1 s，随后采样一次板载 KEY（PA0 低有效）。
 * 在 daemon_run 接管 LED 前调用。校准等待稳温时黄灯常亮，采样及复核时蓝灯闪烁，采样结束后熄灯。
 * 初始化线程仅在需要校准时动态创建实时校准线程，并阻塞等待其完成。
 * 按下 KEY 或无有效历史记录时，等待 47～48 °C 连续稳定 10 s，静止采集 3 s（至少 2400 个陀螺样本）。
 * 否则直接采用保存的零偏，运行期继续升温至目标 47.5 °C。
 * 独占BMI088、DRDY订阅和PWM_HEATER/TIM10；安装旋转固定在 imu_estimate.c。
 * 校准通过flash双扇区保存；复核通过后写入，擦写期间 PWM 保持当前占空比。两条路径均用新加计样本建立倾角，初始 yaw=0。
 * 初始化失败关断后 debug_panic，不得重复初始化。
 * 采样失败或 400 ms 复核失败时，重新进行完整校准。温控故障关热停机，Flash 写失败继续使用 RAM 零偏。
 * 创建一个 High 优先级的 IMU 运行线程。调用方保证静止，串行调用。
 * 该线程等待 DRDY，读取样本、解算并发布姿态快照。独立 imuHeat 线程持续测温并调节加热 PWM。
 * 温度每1.3s读取；50°C、温度读失败、观测间隔超过3s、预热300s超时或控制失败关断。
 * 运行期温控故障保留可用的姿态采样，不检测传感器冻结，不支持运行期重校准。
 */
void imu_init(void);
/** 读取最新有效快照；未初始化调用 debug_panic，仅限任务上下文。
 * 读取时在短调度锁内复制完整快照。
 * 加计超过 5 ms 未更新时内部仅积分陀螺，查询失败；加计恢复并发布新快照后恢复查询。
 * 线加速度影响倾角；yaw 与 totalYaw 限制见 imu_t。
 * DRDY 事件可合并；每个已读取批次在当前线程内直接处理。
 * 中断时间不是硬件采样时间；陀螺样本间隔或事件年龄超过 100 ms 跳过积分，丢失旋转不可恢复。
 * @param[out] out 最新有效机体测量与姿态快照，必须非空；失败保留输出。
 * @return 0 成功；-1 无有效数据、快照内加计样本超过 5 ms 或陀螺样本超过 100 ms。
 */
int imu_getMeasure(imu_t *out);
#endif /* RMCB_IMU_H_ */
