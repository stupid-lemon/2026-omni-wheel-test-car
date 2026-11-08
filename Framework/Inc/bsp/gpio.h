/**
 * @file bsp/gpio.h
 * @brief GPIO 读写与 EXTI 事件分发（板级抽象）
 */

#ifndef RMCB_GPIO_H_
#define RMCB_GPIO_H_

/**
 * @note 任务上下文，由调用方保证；契约违例调用 panic，可恢复错误计数并返回失败。
 */

#include <stdbool.h>
#include <stdint.h>

/** 板级命名 GPIO 引脚（输出脚与 EXTI 源统一枚举） */
typedef enum {
  GPIO_IST8310_RSTN, /**< IST8310 复位（PG6）：输出，低有效，空闲高 */
  GPIO_KEY,          /**< 用户按键（PA0）：EXTI，低电平为按下 */
  GPIO_ACCEL_INT,    /**< BMI088 加计数据就绪（PC4）：EXTI */
  GPIO_GYRO_INT,     /**< BMI088 陀螺数据就绪（PC5）：EXTI */
  GPIO_IST8310_DRDY, /**< IST8310 数据就绪（PG3）：EXTI */
  GPIO_COUNT,
} gpio_t;

/**
 * @brief EXTI 回调函数原型
 * @note 在 ISR 上下文执行，见 registerIrq。
 */
typedef void (*gpio_callback_t)(gpio_t source, bool high, void *context);

/**
 * @brief 读取引脚原始电平
 * @param[in] pin 板级命名引脚
 * @return true = 高电平；false = 低电平
 * @note 对全部枚举脚有效（输出脚回读实际电平）。
 */
bool gpio_read(gpio_t pin);

/**
 * @brief 写输出脚
 * @param[in] pin 板级命名引脚（仅输出脚）
 * @param[in] high true = 输出高电平
 * @note 误用于非输出脚或参数越界时停机
 */
void gpio_write(gpio_t pin, bool high);

/**
 * @brief 注册 EXTI 中断回调
 * @param[in] source EXTI 源（仅中断脚）
 * @param[in] callback 回调，必须非空
 * @param[in] context 回调上下文，原样透传
 * @note 参数非法时停机
 * @note ISR 回调，禁止阻塞、延时、打印；high 为回调时的电平，不是硬件边沿时间。
 *       消抖归上层；重复注册保留原订阅并停机，无注销。
 *       context 在订阅期间有效，回调可能先于注册返回。
 */
void gpio_registerIrq(gpio_t source, gpio_callback_t callback, void *context);

#endif /* RMCB_GPIO_H_ */
