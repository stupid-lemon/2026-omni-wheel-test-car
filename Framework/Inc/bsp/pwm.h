/**
 * @file bsp/pwm.h
 * @brief PWM 通道输出（表驱动，板级抽象）
 */

#ifndef RMCB_PWM_H_
#define RMCB_PWM_H_

/**
 * @note 任务上下文，由调用方保证；契约违例调用 panic，可恢复错误返回失败，不设统计。
 *       共享定时器状态和硬件提交由短时调度锁保护，不支持 ISR 调用。
 */

#include <stdint.h>

/** PWM 输出通道 */
typedef enum {
  PWM_1,      /**< TIM1_CH1  PE9  */
  PWM_2,      /**< TIM1_CH2  PE11 */
  PWM_3,      /**< TIM1_CH3  PE13 */
  PWM_4,      /**< TIM1_CH4  PE14 */
  PWM_5,      /**< TIM8_CH1  PC6  */
  PWM_6,      /**< TIM8_CH2  PI6  */
  PWM_7,      /**< TIM8_CH3  PI7  */
  PWM_LASER,  /**< TIM3_CH3  PC8  */
  PWM_BUZZER, /**< TIM4_CH3  PD14 */
  PWM_LED_R,  /**< TIM5_CH3  PH12 */
  PWM_LED_G,  /**< TIM5_CH2  PH11 */
  PWM_LED_B,  /**< TIM5_CH1  PH10 */
  PWM_HEATER, /**< TIM10_CH1 PF6  */
  PWM_COUNT,
} pwm_t;

/**
 * @brief 启动通道输出
 * @param[in] channel PWM 通道
 * @return 0 成功；-1 HAL 错误；参数非法或定时器未配置频率时停机
 * @note 蜂鸣器 / 激光 / LED / 加热为板上固定用途，周期已按 .ioc 默认配置；
 *       PWM_1-7 必须先 setPeriod 或 setFrequency 再启动。
 */
int pwm_start(pwm_t channel);

/**
 * @brief 停止通道输出
 * @param[in] channel PWM 通道
 * @return 0 成功；-1 HAL 错误；参数非法时停机
 */
int pwm_stop(pwm_t channel);

/**
 * @brief 设置占空比
 * @param[in] channel PWM 通道
 * @param[in] duty 有限占空比，范围 0..1，由调用方保证有限性。
 * @note 参数非法或定时器未配置频率时停机
 * @note 不进行浮点有限性检查。
 * @note 最大比较值钳位为该定时器可表示的最大 ARR 值。
 *       ARR 已达到硬件上限时，100% 请求保留一个低电平计数。
 */
void pwm_setDuty(pwm_t channel, float duty);

/**
 * @brief 按脉宽设置（舵机等按微秒脉宽驱动的设备）
 * @param[in] channel PWM 通道
 * @param[in] pulse_us 脉宽，微秒。换算后的计数超出周期时停机。
 * @note 参数非法、定时器未配置或脉宽超限时停机
 */
void pwm_setPulseUs(pwm_t channel, uint32_t pulse_us);

/**
 * @brief 设置所在定时器的输出周期
 * @param[in] channel PWM 通道
 * @param[in] period_us 目标周期，微秒，必须 > 0
 * @note 参数非法、超出定时器能力或定时器仍有已启动通道时停机
 * @note 同一定时器的通道共享周期；改周期前必须停止该定时器全部已启动通道；
 *       新周期会按已记录的占空比重新换算。周期受整数 PSC/ARR 量化影响，
 *       并非所有请求周期都可精确获得。传入该定时器任一通道作为选择器。
 */
void pwm_setPeriod(pwm_t channel, uint32_t period_us);

/**
 * @brief 设置所在定时器的输出频率
 * @param[in] channel PWM 通道
 * @param[in] frequency_hz 目标频率，必须 > 0
 * @note 参数非法、超出定时器能力或定时器仍有已启动通道时停机
 * @note 与 pwm_setPeriod 共用 PSC/ARR，停通道、占空比换算和整数频率量化约束相同。
 */
void pwm_setFrequency(pwm_t channel, uint32_t frequency_hz);

#endif /* RMCB_PWM_H_ */
