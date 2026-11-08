/**
 * @file device/buzzer.h
 * @brief 板载蜂鸣器控制接口。
 */

#ifndef RMCB_BUZZER_H_
#define RMCB_BUZZER_H_

#include <stdbool.h>
#include <stdint.h>

/** 板载蜂鸣器，由 RTOS 任务串行调用。pwm 初始化后可用。
 * 本模块独占蜂鸣器 PWM 通道和 TIM4 周期。调用方不得同时直接操作。
 * 不创建任务，不延时，不设统计。 */

/** 停音、改频后启动；duty=0 仅停音，频率仍须有效。
 * 独占资源和频率量化见模块说明及 pwm.h；非法参数停机，失败不恢复原音调。
 * 占空比不表示线性音量，0 和 1 不产生持续交变波形。
 * 调用方保证占空比为有限数，模块不做有限性检查。
 * @param[in] frequencyHz 非零频率，Hz，须在 PWM 可表示范围内。
 * @param[in] duty 有限占空比，范围 0..1；0 停止输出。
 * @return 0 成功；-1 PWM 启停失败。
 */
int buzzer_setTone(uint32_t frequencyHz, float duty);

/** 清零占空比并停止通道。
 * @return 停止成功返回 true，否则返回 false。
 */
bool buzzer_stop(void);

#endif /* RMCB_BUZZER_H_ */
