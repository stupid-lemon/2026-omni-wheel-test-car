/**
 * @file device/key.h
 * @brief 板载 KEY 的消抖电平与变化订阅。
 */
#ifndef RMCB_KEY_H_
#define RMCB_KEY_H_

#include <stdbool.h>

/** 消抖后的当前按键状态，不表示单次按压事件。 */
typedef enum {
  KEY_STATE_UNPASSED, /**< 未按下，高电平。 */
  KEY_STATE_PASSED,   /**< 已按下，低电平。 */
} key_state_t;

/** framework_init 后在 RTOS 任务上下文使用；调用方串行管理订阅，不支持 ISR 调用。
 * 无内部线程或队列；EXTI 接受与上次确认状态不同且间隔至少 30 ms 的边沿，立即更新状态并通知。
 * 消抖与订阅通知独立运行，不依赖 key_get。
 * 初始状态采用初始化时的电平，不产生初始通知；轮询和订阅共享状态，互不消费。
 * key_get 将稳定电平映射为当前按键状态，回调仍使用 true 高、false 低。
 * 驱动不产生单次按压事件，不判断长按。
 * 板载 KEY 按下为低电平；中断屏蔽期间无法重建丢失的硬件边沿。
 */

/** 消抖电平变化回调，在 EXTI ISR 中调用，不持有模块临界区。
 * 仅允许有界搬运数据、计数或调用 ISR-safe API；禁止阻塞、延时、打印和分配内存。
 * 不得调用 KEY 任务接口或修改订阅；上下文共享数据由调用方同步。
 * @param high 新的消抖电平，true 高、false 低。
 * @param context 订阅时传入的上下文。
 */
typedef void (*key_callback_t)(bool high, void *context);

/** 读取已消抖的当前按键状态，不采样、不触发通知。
 * 不消费事件，多个任务可独立轮询。
 * @return 低电平为 KEY_STATE_PASSED，高电平为 KEY_STATE_UNPASSED；保持期间重复返回相同状态。
 */
key_state_t key_get(void);

/** 订阅后续消抖电平变化，不立即回调；同时只允许一个订阅。
 * 重复订阅或空回调调用 panic；轮询不影响通知。
 * @param callback 非空回调，约束见 key_callback_t。
 * @param context 回调上下文，取消订阅返回前须持续有效。
 */
void key_subscribe(key_callback_t callback, void *context);

/** 取消订阅，返回后没有旧回调仍在运行；没有订阅时无操作。
 */
void key_unsubscribe(void);

#endif /* RMCB_KEY_H_ */
