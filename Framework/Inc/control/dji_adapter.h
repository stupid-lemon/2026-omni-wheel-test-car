/**
 * @file control/dji_adapter.h
 * @brief 直接连接 motor_dji_t 的 controller 回调，无适配器对象。
 * @details 电机须预先创建并通过驱动显式恢复。回调只读反馈、提交命令，不停止或复位设备。
 * 反馈有效性沿用 DJI 驱动的在线判据；电流目标有效期由电机驱动管理。
 * 位置和速度均取自输出轴，单位由回调后缀指定。回调不使用 dt_s。
 * PID 负责算法限幅，超出型号协议电流范围时驱动调用 debug_panic。
 * controller 停止后不再刷新，命令到期后组帧时对应槽位填零；反馈无效或超时才锁定离线。
 */
#ifndef RMCB_DJI_ADAPTER_H_
#define RMCB_DJI_ADAPTER_H_
#include "control/controller.h"

/** 读取有效的输出轴连续位置。
 * @param context 已登记 motor_dji_t。
 * @param dt_s 本轮步长，单位 s。
 * @param output 非空位置输出，deg，失败保持不变。
 * @return 0 成功，-1 反馈无效。
 */
int controller_dji_pullPosition_deg(void *context, float dt_s, float *output);
/** 读取输出轴连续位置，单位 rad，其余契约同 controller_dji_pullPosition_deg。 */
int controller_dji_pullPosition_rad(void *context, float dt_s, float *output);
/** 读取新鲜有效的速度。
 * @param context 已登记 motor_dji_t。
 * @param dt_s 本轮步长，单位 s。
 * @param output 非空速度输出，deg/s，失败保持不变。
 * @return 0 成功，-1 反馈无效。
 */
int controller_dji_pullVelocity_deg_s(void *context, float dt_s, float *output);
/** 读取输出轴速度，单位 rad/s，其余契约同 controller_dji_pullVelocity_deg_s。 */
int controller_dji_pullVelocity_rad_s(void *context, float dt_s, float *output);
/** 读取输出轴速度，单位 rpm，其余契约同 controller_dji_pullVelocity_deg_s。 */
int controller_dji_pullVelocity_rpm(void *context, float dt_s, float *output);
/** 向驱动提交有期限电流，不执行设备恢复。
 * @param context 已登记 motor_dji_t。
 * @param dt_s 本轮步长，单位 s。
 * @param current_A 有限电流，A，受电机型号协议电流范围限制；超限停机。
 * @return 调用驱动设置接口后返回 0；离线时由驱动忽略目标。
 */
int controller_dji_pushCurrent(void *context, float dt_s, float current_A);
#endif
