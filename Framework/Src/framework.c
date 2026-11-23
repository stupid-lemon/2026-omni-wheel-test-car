#include "framework.h"

void dwt_init(void);
void watchdog_init(void);
void gpio_init(void);
void key_init(void);
void pwm_init(void);
void spi_init(void);
void i2c_init(void);
void adc_init(void);
void flash_init(void);
void can_init(void);
void uart_init(void);
void usb_init(void);

void framework_init(void) {
  /* 建立时间基准和板载基础输出。 */
  dwt_init();
  watchdog_init();
  gpio_init();
  key_init();
  pwm_init();

  /* 创建设备访问所需的传输和同步资源。 */
  spi_init();
  i2c_init();
  adc_init();
  flash_init();

  /* 启动异步通信任务并准备 USB 接收缓冲。 */
  can_init();
  uart_init();
  usb_init();
}
