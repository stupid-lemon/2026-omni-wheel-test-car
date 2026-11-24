/**
 * @file control/pid_adapter.h
 * @brief 直接使用 pid_t 的 controller 回调，无适配器对象或额外历史。
 * @details PID 由调用方创建，运行期由控制线程独占；参考和 dt 有效性由 controller 检查。
 */
#ifndef RMCB_PID_ADAPTER_H_
#define RMCB_PID_ADAPTER_H_
#include "control/controller.h"

/** 使用本轮标量输入和参考推进现有 PID。
 * @param context 已创建 pid_t。
 * @param dt_s 本轮步长，单位 s，为正且有限。
 * @param reference 有限目标，与 input 同单位。
 * @param input 有限测量。
 * @param output 非空结果，输出受 PID 配置限幅。
 * @return 0；非法参数停机。
 */
int controller_pid_update(void *context, float dt_s, float reference, float input, float *output);
/** 清除 PID 历史，积分初值为 0，不访问任何设备。
 * @param context 已创建 pid_t。
 * @return 0。
 */
int controller_pid_reset(void *context);

/** 构造 PID 计算阶段；pid_ptr 为已创建的 pid_t *，只求值一次。
 * 返回结构体值，可用于初始化或赋值；停止保留历史，复位清除历史。
 */
#define CONTROLLER_PID_UPDATE(pid_ptr) \
  ((controller_update_t){.func = controller_pid_update, .context = (pid_ptr), \
                         .reset = controller_pid_reset})
#endif
