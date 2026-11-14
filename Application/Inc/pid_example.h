#ifndef RMCB_PID_EXAMPLE_H_
#define RMCB_PID_EXAMPLE_H_

/** 常驻业务线程入口；robot_main 创建一次。
 * 线程入口创建 PID，以固定 dt = 0.001 秒控制无量纲一阶模拟对象，每轮延时 1 ms。
 * 目标为 ±1 方波，每 1000 ms 翻转一次，相位以系统启动时间为基准；输出限幅为 ±2；不访问电机或初始化框架模块。
 * 不得直接调用或返回，不支持并发或 ISR 调用。
 * @param argument 未使用，创建时传 NULL。
 */
void pid_example_task(void *argument);

#endif /* RMCB_PID_EXAMPLE_H_ */
