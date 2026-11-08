/**
 * @file device/key.h
 * @brief 板载 KEY 的消抖按压事件。
 */
#ifndef RMCB_KEY_H_
#define RMCB_KEY_H_

#include <stdbool.h>

/** 采样板载 KEY 并取得一次新的有效按压；按下为低电平，状态连续采样保持至少 30 ms 后确认。
 * framework_init 初始化后，由同一任务串行轮询；无内部线程、队列、延时或动态分配，不支持 ISR。
 * 初始化时已经按下不产生事件，须先消抖确认松开；长按只报告一次，松开后才能报告下一次按下。
 * 推荐每 10 ms 调用；不保存轮询间发生的边沿，短于轮询间隔的变化可能漏检。
 * 单消费者使用，返回即消费本次事件，不同业务不得分别轮询同一按键。
 * @return 本次确认新的按下为 true，否则为 false。
 */
bool key_pollPress(void);

#endif /* RMCB_KEY_H_ */
