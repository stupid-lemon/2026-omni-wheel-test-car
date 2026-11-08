/**
 * @file device/led.h
 * @brief 板载 RGB LED 控制接口。
 */

#ifndef RMCB_LED_H_
#define RMCB_LED_H_

#include <stdbool.h>
#include <stdint.h>

/** 板载 RGB LED，由 RTOS 任务串行调用。pwm 初始化后可用。
 * 本模块独占 RGB PWM 通道；调用方不得同时直接操作这些通道或 TIM5 周期。
 * 不创建任务，不延时，不设统计。 */

/** 设置并启动 RGB：占空比=颜色/255×brightness，无 gamma 校正；全黑或零亮度关闭。
 * 颜色分通道更新；启动前确认全部停止，启动失败清零并尝试停掉全部通道，不恢复原颜色。
 * 非法亮度调用 panic。
 * 调用方保证亮度为有限数，模块不做有限性检查。
 * @param[in] red 红通道颜色值，范围 0..255。
 * @param[in] green 绿通道颜色值，范围 0..255。
 * @param[in] blue 蓝通道颜色值，范围 0..255。
 * @param[in] brightness 有限的整体亮度，范围 0..1。
 * @return 0 成功；-1 PWM 启停失败。
 */
int led_setColor(uint8_t red, uint8_t green, uint8_t blue, float brightness);

/** 清零并停止全部通道；单通道失败仍继续处理其余通道。
 * @return 全部通道停止成功返回 true，否则返回 false。
 */
bool led_off(void);

#endif /* RMCB_LED_H_ */
