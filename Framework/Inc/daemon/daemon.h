#ifndef RMCB_DAEMON_H_
#define RMCB_DAEMON_H_

/**
 * 在 robot_main 末尾调用一次，在当前任务中常驻运行。
 * 独占当前任务的默认通知槽，进入时该槽须无待处理通知。
 * 调用前，旧使用者须停止处理 KEY、取消旧订阅并结束全部 LED 写入。
 * 运行期间，其他任务不得写 LED、修改 KEY 订阅或消费 KEY 事件。
 * 初始化及呼吸停止时蓝灯常亮；每次消抖按下沿切换蓝灯常亮与绿色呼吸灯。
 * 订阅时已经按下的电平不触发切换，松开后可再次按下。
 * 重复调用时调用 panic。
 */
void daemon_run(void);

#endif
