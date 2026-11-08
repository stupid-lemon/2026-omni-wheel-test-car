#include "bsp/gpio.h"

#include "FreeRTOS.h"
#include "main.h"
#include "task.h"

#include "core/panic.h"

/* 引脚表：输出脚仅 IST8310_RSTN，其余为 EXTI 输入；引脚号在板上唯一，按引脚号映射即无歧义。
 * it.c 已由 CubeMX 生成 EXTI0 / EXTI3 / EXTI4 / EXTI9_5 处理函数，此处只实现回调。 */

/** 逻辑 GPIO 的硬件映射与方向。 */
typedef struct {
  GPIO_TypeDef *port; /**< GPIO 端口。 */
  uint16_t pin;       /**< HAL GPIO 引脚掩码。 */
  bool output;        /**< 是否允许作为输出写入。 */
} pin_desc_t;

static const pin_desc_t pins[GPIO_COUNT] = {
    {IST8310_RSTN_GPIO_Port, IST8310_RSTN_Pin, true},  {KEY_GPIO_Port, KEY_Pin, false},
    {ACCEL_INT_GPIO_Port, ACCEL_INT_Pin, false},       {GYRO_INT_GPIO_Port, GYRO_INT_Pin, false},
    {IST8310_DRDY_GPIO_Port, IST8310_DRDY_Pin, false},
};

static struct {
  gpio_callback_t fn;
  void *context; /**< 调用方提供的回调上下文。 */
} callbacks[GPIO_COUNT];

void gpio_init(void) { HAL_GPIO_WritePin(IST8310_RSTN_GPIO_Port, IST8310_RSTN_Pin, GPIO_PIN_SET); }

bool gpio_read(gpio_t pin) {
  if ((unsigned)pin >= GPIO_COUNT)
    panic("GPIO fatal error");
  return HAL_GPIO_ReadPin(pins[pin].port, pins[pin].pin) == GPIO_PIN_SET;
}

void gpio_write(gpio_t pin, bool high) {
  if ((unsigned)pin >= GPIO_COUNT || !pins[pin].output)
    panic("GPIO fatal error");
  HAL_GPIO_WritePin(pins[pin].port, pins[pin].pin, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void gpio_registerIrq(gpio_t source, gpio_callback_t callback, void *context) {
  if ((unsigned)source >= GPIO_COUNT)
    panic("GPIO fatal error");
  if (pins[source].output || !callback)
    panic("GPIO fatal error");
  taskENTER_CRITICAL();
  if (callbacks[source].fn != NULL) {
    panic("GPIO fatal error");
  }
  callbacks[source].fn = callback;
  callbacks[source].context = context;
  taskEXIT_CRITICAL();
}

void HAL_GPIO_EXTI_Callback(uint16_t pin) {
  for (unsigned source = 0; source < GPIO_COUNT; ++source) {
    if (pins[source].output || pins[source].pin != pin)
      continue;
    gpio_callback_t fn = callbacks[source].fn;
    if (fn) {
      fn((gpio_t)source, HAL_GPIO_ReadPin(pins[source].port, pin) == GPIO_PIN_SET, callbacks[source].context);
    }
    return;
  }
}
