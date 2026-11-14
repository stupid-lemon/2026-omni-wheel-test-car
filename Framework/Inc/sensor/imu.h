/**
 * @file sensor/imu.h
 * @brief IMU 温控、校准与姿态快照接口。
 *
 * @details
 * 初始化后调用方不得直接读取或重新初始化 BMI088；无停止/反初始化，重建参考姿态须复位系统。
 * 温控故障锁定至复位，后续成功读取温度只恢复温度查询，不解除加热故障。
 * 预热占空比为 100%，PID 控温上限为 50%；故障关断先清零占空比再停止 PWM，响应依赖任务调度和温度更新。
 * TIM10 调试冻结不保证关断加热，停核前必须明确关闭输出。
 * 浮点数据不做有限性检查；温度和校准保留约定的范围检查。
 */

#ifndef RMCB_IMU_H_
#define RMCB_IMU_H_

#include "math/quaternion.h"
#include <stdbool.h>
#include <stdint.h>

/** IMU 温控阶段或锁停原因。 */
typedef enum {
  IMU_TEMPERATURE_OFF,           /**< 加热关闭。 */
  IMU_TEMPERATURE_PREHEATING,    /**< 最大允许占空比预热。 */
  IMU_TEMPERATURE_REGULATING,    /**< PID 恒温调节。 */
  IMU_TEMPERATURE_READY,         /**< 温度已满足稳定条件。 */
  IMU_TEMPERATURE_SENSOR_ERROR,  /**< 温度读取失败。 */
  IMU_TEMPERATURE_OVER_LIMIT,    /**< 达到超温关断阈值。 */
  IMU_TEMPERATURE_TIMING_ERROR,  /**< 温度观测间隔超限。 */
  IMU_TEMPERATURE_TIMEOUT,       /**< 预热未在预算内完成。 */
  IMU_TEMPERATURE_CONTROL_ERROR, /**< 温控算法计算失败。 */
  IMU_TEMPERATURE_PWM_ERROR,     /**< 加热 PWM 启停失败。 */
} imu_temperature_status_t;

/** 仅供调试观察，不构成与 imu_getMeasure 数据的一致快照。 */
extern volatile imu_temperature_status_t imu_temperature_status;

/** 仅供调试器观测，不是一致快照；序号按 uint32_t 回绕。 */
typedef struct {
  uint32_t accelSequence; /**< 最近处理的加计事件序号。 */
  uint32_t gyroSequence;  /**< 最近处理的陀螺事件序号。 */
  uint32_t accelMerged;   /**< 合并的加计事件数。 */
  uint32_t gyroMerged;    /**< 合并的陀螺事件数。 */
  uint32_t accelRejected; /**< 拒绝的加计样本数。 */
  uint32_t gyroRejected;  /**< 拒绝的陀螺样本数。 */
  uint32_t sampleDropped; /**< 采集到解算的队列满时丢弃的新批次数。 */
  uint32_t updates;       /**< 成功发布的姿态更新次数。 */
  uint32_t maxLatencyUs;  /**< 最大陀螺事件处理延迟，微秒。 */
  bool loadedCalibration; /**< 是否使用了保存的零偏校准值。 */
} imu_stats_t;
/** IMU 调试统计，不构成一致快照。 */
extern volatile imu_stats_t imu_stats;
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
/** 请求本次初始化强制校准；须在 imu_init 前调用，初始化后调用属于契约违例。 */
void imu_recalibrate(void);
/**
 * 阻塞初始化：预热至45°C转PID，目标47.5°C；47～48°C连续稳定10s后校准。
 * 入口采样板载KEY（PA0低有效），按下时忽略保存零偏；也可提前调用imu_recalibrate。
 * 只采样一次，不检测长按或运行期按键；调用方须在进入初始化前稳定按住。
 * 新零偏采集3s且至少2400个新陀螺样本；保存值静止验证400ms且至少320样本。
 * 独占BMI088、DRDY订阅和PWM_HEATER/TIM10；参数及安装旋转固定在imu.c。
 * 校准通过flash双扇区保存；擦写前关闭加热，之后重新稳定并建立倾角，初始yaw=0。
 * 初始化失败关断后 debug_panic，不得重复初始化。
 * 保存零偏验证中采样失败停机，只有零偏不匹配才转完整校准；Flash 写失败继续使用 RAM 零偏。
 * 保存流程后须重新稳定并复核，复核失败关断并停机，不回退到旧校准。
 * 创建 High 采集线程和 BelowNormal 解算线程。调用方保证静止，串行调用。
 * 运行期仅采集线程访问 BMI088、读取温度并控制加热，解算线程发布姿态快照。
 * 温度每1.3s读取；50°C、温度读失败、观测间隔超过3s、预热300s超时或控制失败关断。
 * 运行期温控故障保留可用的姿态采样，不检测传感器冻结，不支持运行期重校准。
 */
void imu_init(void);
/** 读取最新有效快照；未初始化调用 debug_panic，查询任务须高于 BelowNormal，禁止 ISR 调用。
 * 复制快照期间不得阻塞；依赖单核及读者高于解算线程，调用方不得降低该优先级关系。
 * 加计超过 5 ms 未更新时内部仅积分陀螺，查询失败；加计恢复并发布新快照后恢复查询。
 * 线加速度影响倾角；yaw 与 totalYaw 限制见 imu_t。
 * DRDY 事件可合并；已读取批次使用 16 项 SPSC 队列，满时丢弃新批次并计数。
 * 中断时间不是硬件采样时间；间隔或排队时间超过 100 ms 跳过积分，丢失旋转不可恢复。
 * @param[out] out 最新有效机体测量与姿态快照，必须非空；失败保留输出。
 * @return 0 成功；-1 无有效数据、快照内加计样本超过 5 ms 或陀螺样本超过 100 ms。
 */
int imu_getMeasure(imu_t *out);
/** 读取独立温度快照；上下文要求同 imu_getMeasure，不代表加热器处于正常状态。
 * @param[out] out 非空温度，°C；失败保留输出。
 * @return 0 最近一次读取成功且不超过 3 s；-1 未取得有效温度、读取失败或过期。
 */
int imu_getTemperature(float *out);
#endif /* RMCB_IMU_H_ */
