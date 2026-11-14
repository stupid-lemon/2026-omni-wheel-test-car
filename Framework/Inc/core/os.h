/**
 * @file core/os.h
 * @brief 业务任务、毫秒时间与调度锁接口。
 */
#ifndef RMCB_OS_H_
#define RMCB_OS_H_

#include <stdint.h>

/** 仅供调度器启动后的任务调用，不支持 ISR。系统节拍为 1 kHz。
 * 创建和延时要求调度未锁定；时间与调度锁接口允许调度已锁定。
 * 调用方保证上下文与调度状态，接口不重复检测。
 */

/** 业务任务优先级，从低到高；不暴露 RTOS 类型。 */
typedef enum {
  OS_PRIORITY_LOW = 8,           /**< 低优先级。 */
  OS_PRIORITY_BELOW_NORMAL = 16, /**< 低于普通。 */
  OS_PRIORITY_NORMAL = 24,       /**< 普通业务。 */
  OS_PRIORITY_ABOVE_NORMAL = 32, /**< 高于普通。 */
  OS_PRIORITY_HIGH = 40,         /**< 高优先级。 */
  OS_PRIORITY_REALTIME = 48,     /**< 实时优先级。 */
} os_priority_t;

/** 业务任务入口，长期运行，不得返回。 */
typedef void (*os_entry_t)(void *argument);

/** 创建指定优先级的常驻业务任务；从 heap_4 分配，不提供句柄、退出或删除接口。
 * 新任务可能在本函数返回前运行；非法参数或创建失败直接 panic。
 * @param name 非空任务名称字符串。
 * @param entry 非空任务入口，不得返回。
 * @param argument 入口参数，可为 NULL；调用方保证使用期间有效。
 * @param stackWords 栈大小，32 位字数；128..65535。调用方验证业务栈水位。
 * @param priority os_priority_t 中定义的优先级；调用方保证低优先级框架任务能获得运行时间。
 */
void os_createTask(const char *name, os_entry_t entry, void *argument, uint32_t stackWords, os_priority_t priority);

/** @return 启动后的毫秒数，按 uint32_t 回绕。 */
uint32_t os_getTime(void);

/** 锁定任务调度，不屏蔽 ISR；锁内不得阻塞。
 * @return 原锁状态，0 为未锁定，1 为已锁定，须按嵌套顺序配对恢复。
 */
int32_t os_lockScheduler(void);
/** 恢复配对 lockScheduler 返回的状态，保留外层锁。
 * @param[in] previous 配对 os_lockScheduler 返回的原调度锁状态。
 */
void os_restoreScheduler(int32_t previous);

/** 相对延时。
 * @param[in] ms 延时时长，毫秒；0 立即返回。
 */
void os_delay(uint32_t ms);
/** 延时至绝对毫秒时刻，已到期立即返回，支持 uint32_t 回绕。
 * @param[in] ms 与 os_getTime 同基准的截止时刻，未来距离必须小于 2^31 ms。
 */
void os_delayUntil(uint32_t ms);

#endif /* RMCB_OS_H_ */
