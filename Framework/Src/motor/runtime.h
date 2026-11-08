#ifndef RMCB_MOTOR_RUNTIME_H_
#define RMCB_MOTOR_RUNTIME_H_

/* 电机设计：各协议独立定义 _t、_config_t、_measure_t，多字段命令定义 _command_t。
 * DJI 电流直接传 float，目标为 targetCurrent；配置直接含所需字段，不组合公共电机类型、不设置 motor.h。
 * 公共头提供调用方静态分配所需完整存储，运行状态留在驱动对象，不额外公开辅助存储类型；create 不动态分配对象。
 * 协议模块静态零初始化，无独立 init；仅 motor_init 创建发送线程，process 只通过同组私有 runtime 登记，不对业务公开。
 * CAN 地址占用由 bsp/can 检查，不承载电机调度或协议状态。
 * 登记在 motor_init 后由调用方串行执行，允许运行期追加。
 * 调用方持调度锁；任务对发送表的数量、成员和对象访问使用同一调度锁。
 * 每个 DJI 命令组或 DM 对象占一项，不超过两路 CAN 的 16 个端点预算。
 * process 在 motor 任务的短时调度锁内执行，不得阻塞或创建任务。 */
void motorRuntime_requireRegistration(void);
void motorRuntime_register(void (*process)(void *), void *context);

#endif /* RMCB_MOTOR_RUNTIME_H_ */
