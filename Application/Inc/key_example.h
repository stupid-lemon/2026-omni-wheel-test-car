#ifndef RMCB_KEY_EXAMPLE_H_
#define RMCB_KEY_EXAMPLE_H_

/** 常驻 KEY 示例线程；framework_init 后由 robot_main 创建一次。
 * 每 10 ms 轮询消抖电平，业务判断高到低变化并切换绿色 LED。
 * 调用方保证示例运行期间没有其他任务同时修改 RGB 输出。
 * 线程入口关闭 LED；每次按压切换业务开关状态，LED 操作不返回硬件执行结果。
 * 不得直接调用或返回，不支持并发或 ISR 调用。
 * @param argument 未使用，创建时传 NULL。
 */
void key_example_task(void *argument);

#endif /* RMCB_KEY_EXAMPLE_H_ */
