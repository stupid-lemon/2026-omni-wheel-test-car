/**
 * @file framework.h
 * @brief 框架板级支持初始化入口。
 */
#ifndef RMCB_FRAMEWORK_H_
#define RMCB_FRAMEWORK_H_

/** HAL、时钟和 CubeMX 外设初始化完成后，在 default_task 的任务上下文调用一次。
 * 默认初始化时间机制、板载基础设备和传输模块，创建模块所需同步对象及 CAN/UART 任务。
 * 完成后进入 robot_main，由业务按需初始化上层框架组件。
 */
void framework_init(void);

#endif /* RMCB_FRAMEWORK_H_ */
