/**
 * @file core/dwt.h
 * @brief 基于 DWT CYCCNT 的微秒级计时（板级抽象）
 */

#ifndef RMCB_DWT_H_
#define RMCB_DWT_H_

/**
 * @note 未标注 ISR-safe 的接口由任务调用；调用方保证上下文，契约违例调用 panic。
 */

#include <stdint.h>

/**
 * @brief 获取自模块初始化起的累计微秒（64 位）
 * @return 累计微秒数
 * @note FreeRTOS 静态周期定时器每 1 s 保活；调度器启动前或 timer 线程无法运行超过 CYCCNT 回绕周期（168 MHz 下约 25.6
 * s）时不保证累计正确。 仅任务上下文；业务毫秒计时使用 core/os.h。
 */
uint64_t dwt_getUs(void);

/**
 * @brief 累计微秒的 ISR 安全版本
 * @return 累计微秒数
 * @note ISR-safe，与 getUs 共享累计状态；仅允许 FreeRTOS API 中断优先级（当前数值 >= 5）。
 *       任务与 ISR 分别使用对应临界区互斥；更高紧急度中断不受 BASEPRI 屏蔽，禁止调用。
 */
uint64_t dwt_getUsFromIsr(void);

/**
 * @brief 微秒级短忙等待
 * @param[in] us 等待时长，上限 1000us
 * @note 参数超限或未初始化时停机
 * @note 仅任务上下文短忙等待，不释放 CPU。
 */
void dwt_delayUs(uint32_t us);

#endif /* RMCB_DWT_H_ */
