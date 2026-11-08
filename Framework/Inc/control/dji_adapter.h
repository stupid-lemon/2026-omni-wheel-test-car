/**
 * @file control/dji_adapter.h
 * @brief 直接连接 motor_dji_t 的 controller 回调，无适配器对象。
 * @details 电机须预先创建并通过驱动显式恢复。回调只读反馈、提交命令，不停止或复位设备。
 * 标准回调固定反馈年龄小于 10 ms、命令期限 20 ms；其他策略由业务提供自定义回调。
 * 位置/速度使用驱动输出轴 deg、deg/s，不重复处理方向和减速比。
 * PID 负责算法限幅，驱动按登记的 outputLimit 最终拒绝超限电流，不静默裁剪。
 * controller 停止后不再刷新，驱动在命令到期后清零并锁定离线；不表示机械静止。
 */
#ifndef RMCB_DJI_ADAPTER_H_
#define RMCB_DJI_ADAPTER_H_
#include "control/controller.h"

/** 标准反馈年龄上限，ms，不含边界。 */
#define CONTROLLER_DJI_FEEDBACK_MAX_AGE_MS 10U
/** 标准命令期限，ms。 */
#define CONTROLLER_DJI_COMMAND_LIFETIME_MS 20U

/** 读取新鲜有效的位置。
 * @param from 已登记 motor_dji_t。
 * @param cycle 当前周期。
 * @param input 非空位置输出，deg，失败保持不变。
 * @return 0 成功，-1 反馈无效或年龄超限。
 */
int controller_dji_pullPosition(void *from, const controller_cycle_t *cycle, float *input);
/** 读取新鲜有效的速度。
 * @param from 已登记 motor_dji_t。
 * @param cycle 当前周期。
 * @param input 非空速度输出，deg/s，失败保持不变。
 * @return 0 成功，-1 反馈无效或年龄超限。
 */
int controller_dji_pullVelocity(void *from, const controller_cycle_t *cycle, float *input);
/** 向驱动提交有期限电流，不执行设备恢复。
 * @param to 已登记 motor_dji_t。
 * @param cycle 当前周期。
 * @param output 有限电流，A，受电机 outputLimit 限制。
 * @return 0 软件接受；-1 离线或超限；实际过期清理由驱动负责。
 */
int controller_dji_pushCurrent(void *to, const controller_cycle_t *cycle, float output);
#endif
