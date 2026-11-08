#include "bsp/usb.h"

#include "FreeRTOS.h"
#include "main.h"
#include "task.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include <stdbool.h>
#include <string.h>

#include "algorithm/ringbuffer.h"
#include "core/panic.h"

/* USB FS 使用 hUsbDeviceFS；CDC_Receive_FS 推入 Rx 环，Tx 静态缓冲在忙时不覆盖。 */

extern USBD_HandleTypeDef hUsbDeviceFS;

static uint8_t rxStorage[512];
static ringbuffer_t rx;
static uint8_t tx[512];
static bool txReserved;
volatile usb_stats_t usb_stats[1];

void usb_init(void) { ringbuffer_create(&rx, rxStorage, sizeof(rxStorage)); }

size_t usb_read(uint8_t *buffer, size_t capacity) {
  if (!capacity)
    return 0;
  if (!buffer)
    panic("USB fatal error");
  /* SPSC：CDC 中断只写 head，本函数只写 tail，无需临界区；
   * dropped 由中断侧累加，消费侧独占更新统计镜像。 */
  size_t count = ringbuffer_read(&rx, buffer, capacity);
  usb_stats[0].rx_dropped = rx.dropped;
  return count;
}

int usb_write(const uint8_t *data, size_t length) {
  if (!data || !length || length > sizeof(tx))
    panic("USB fatal error");

  /* 先独占静态缓冲；拷贝期间允许断连中断，提交时重新取得当前 CDC 状态。 */
  taskENTER_CRITICAL();
  if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED || hUsbDeviceFS.pClassData == NULL) {
    usb_stats[0].tx_dropped += (uint32_t)length;
    taskEXIT_CRITICAL();
    return -1;
  }
  USBD_CDC_HandleTypeDef *cdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
  if (txReserved || cdc->TxState) {
    usb_stats[0].tx_dropped += (uint32_t)length;
    taskEXIT_CRITICAL();
    return -1;
  }
  txReserved = true;
  taskEXIT_CRITICAL();

  memcpy(tx, data, length);

  taskENTER_CRITICAL();
  uint8_t result = USBD_FAIL;
  if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && hUsbDeviceFS.pClassData != NULL) {
    result = CDC_Transmit_FS(tx, (uint16_t)length);
  }
  txReserved = false;
  if (result != USBD_OK) {
    usb_stats[0].tx_dropped += (uint32_t)length;
  }
  taskEXIT_CRITICAL();
  if (result != USBD_OK) {
    return -1;
  } else {
    return 0;
  }
}

/* CDC 接收挂接点：仅由生成代码 CDC_Receive_FS 调用，声明位于 usbd_cdc_if.c
 * 的 USER CODE 段（内部符号不进公共头文件）。 */
void usb_onRx(const uint8_t *data, size_t length) {
  if (!data && length)
    panic("USB fatal error");
  /* 批量写入：一次 CDC 包一次 memcpy，空间不足时丢弃多余字节并计入 dropped（镜像在读取侧）。 */
  (void)ringbuffer_write(&rx, data, length);
}
