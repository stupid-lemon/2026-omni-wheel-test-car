#ifndef RMCB_MOTOR_EXAMPLE_H_
#define RMCB_MOTOR_EXAMPLE_H_

/** 常驻业务线程入口；robot_main 完成 motor 初始化后创建一次。
 * 线程入口创建电机，独占业务侧电机操作；不复位电机。
 * 每轮读取运动反馈，仅在反馈有效时提交固定 0.5 A 电流，然后延时 1 ms，不使用 PID。
 * measure 保存最近有效快照，供调试器观察；读取失败时停止电流输出，不自动复位。
 * 不初始化框架模块，不得直接调用或返回，不支持并发或 ISR 调用。
 * @param argument 未使用，创建时传 NULL。
 */
void motor_example_task(void *argument);

#endif /* RMCB_MOTOR_EXAMPLE_H_ */
