#include "framework.h"

void dwt_init(void);
void watchdog_init(void);
void gpio_init(void);
void pwm_init(void);
void can_init(void);
void uart_init(void);
void usb_init(void);

void framework_init(void) {
  /* 建立时间基准和板载基础输出。 */
  dwt_init();
  watchdog_init();
  gpio_init();
  pwm_init();

  /* 启动 CAN/UART 收发任务，并准备 USB 缓冲。 */
  can_init();
  uart_init();
  usb_init();
}
