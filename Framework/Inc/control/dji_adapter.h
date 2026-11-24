/**
 * @file control/dji_adapter.h
 * @brief 直接连接 motor_dji_t 的 controller 回调，无适配器对象。
 * @details 电机须预先创建；输出阶段可通过 stop/reset 钩子停止或复位驱动。
 * 反馈有效性沿用 DJI 驱动的在线判据；电流目标有效期由电机驱动管理。
 * 位置和速度均取自输出轴，单位由回调后缀指定。回调不使用 dt_s。
 * PID 负责算法限幅，超出型号协议电流范围时驱动调用 debug_panic。
 * stop 撤销电流目标，reset 清零累计位置并尝试恢复在线；反馈无效或超时才锁定离线。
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

/** 停止钩子：撤销目标和所在组的 CAN 待发帧，下轮组帧发送零电流，不等价于失能。
 * @param context 已登记 motor_dji_t *。
 * @return 0。
 */
int controller_dji_stop(void *context);
/** 复位钩子：清零命令和累计位置，以新鲜反馈建立累计零点并恢复在线，不等待新帧。
 * @param context 已登记 motor_dji_t *。
 * @return 0 成功；-1 无新鲜反馈，保持离线和零命令。
 */
int controller_dji_reset(void *context);

/** 构造 DJI 阶段，参数均为已登记的 motor_dji_t *，只求值一次。
 * 返回对应阶段的结构体值，可用于初始化或赋值。
 * pull 的 stop/reset 留空；push 绑定驱动停止/复位，避免同一电机重复复位。
 * 仅使用 pull 时可手动绑定 controller_dji_stop/controller_dji_reset；每台电机只绑定一处。
 * 例如：.pull = CONTROLLER_DJI_PULL_VELOCITY_RPM(&motor)。
 */
#define CONTROLLER_DJI_PULL_POSITION_DEG(motor_ptr) \
  ((controller_pull_t){.func = controller_dji_pullPosition_deg, .context = (motor_ptr)})
#define CONTROLLER_DJI_PULL_POSITION_RAD(motor_ptr) \
  ((controller_pull_t){.func = controller_dji_pullPosition_rad, .context = (motor_ptr)})
#define CONTROLLER_DJI_PULL_VELOCITY_DEG_S(motor_ptr) \
  ((controller_pull_t){.func = controller_dji_pullVelocity_deg_s, .context = (motor_ptr)})
#define CONTROLLER_DJI_PULL_VELOCITY_RAD_S(motor_ptr) \
  ((controller_pull_t){.func = controller_dji_pullVelocity_rad_s, .context = (motor_ptr)})
#define CONTROLLER_DJI_PULL_VELOCITY_RPM(motor_ptr) \
  ((controller_pull_t){.func = controller_dji_pullVelocity_rpm, .context = (motor_ptr)})
#define CONTROLLER_DJI_PUSH_CURRENT(motor_ptr) \
  ((controller_push_t){.func = controller_dji_pushCurrent, .context = (motor_ptr), \
                       .stop = controller_dji_stop, .reset = controller_dji_reset})
#endif
