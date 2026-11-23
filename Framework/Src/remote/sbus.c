#include "remote/sbus.h"

#include "debug/panic.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stddef.h>
#include <string.h>

#define SBUS_CHANNEL_MASK 0x07FFU

#define SBUS_TIMEOUT_MS 100U

static int isFrameValid(const uint8_t *data) {
  if (data[0] != 0x0FU)
    return 0;
  if (data[24] != 0x00U)
    return 0;
  if ((data[23] & 0xF0U) != 0U)
    return 0;
  return 1;
}

static void decodeSbus(remote_sbus_t *receiver) {
  const uint8_t *data = receiver->frame;
  for (unsigned i = 0; i < 16; ++i) {
    unsigned bit = i * 11U;
    unsigned byte = 1U + bit / 8U;
    uint32_t bits = (uint32_t)data[byte] | ((uint32_t)data[byte + 1U] << 8) | ((uint32_t)data[byte + 2U] << 16);
    uint16_t value = (uint16_t)((bits >> (bit % 8U)) & SBUS_CHANNEL_MASK);
    if (value <= REMOTE_SBUS_CHANNEL_MIN) {
      receiver->channel[i] = -1.0f;
    } else if (value >= REMOTE_SBUS_CHANNEL_MAX) {
      receiver->channel[i] = 1.0f;
    } else if (value < REMOTE_SBUS_CHANNEL_CENTER) {
      receiver->channel[i] = ((int32_t)value - REMOTE_SBUS_CHANNEL_CENTER) / REMOTE_SBUS_CHANNEL_LOW_RANGE;
    } else {
      receiver->channel[i] = ((int32_t)value - REMOTE_SBUS_CHANNEL_CENTER) / REMOTE_SBUS_CHANNEL_HIGH_RANGE;
    }
  }
  receiver->channel17 = (data[23] & 0x01U) != 0;
  receiver->channel18 = (data[23] & 0x02U) != 0;
}

static void onRx(uart_t port, const uint8_t *data, uint16_t length, uint32_t receivedAt_ms, void *context) {
  (void)port;
  (void)length;
  if (!isFrameValid(data))
    return;
  remote_sbus_t *receiver = context;

  vTaskSuspendAll();
  if ((data[23] & 0x0CU) != 0U) {
    watchdog_expire(receiver->online);
  } else {
    memcpy(receiver->frame, data, sizeof(receiver->frame));
    watchdog_feed(receiver->online, receivedAt_ms);
  }
  (void)xTaskResumeAll();
}

void remote_sbus_create(remote_sbus_t *receiver, uart_t port) {
  if (!receiver || receiver->online || (unsigned)port >= UART_COUNT)
    debug_panic("SBUS invalid create");
  receiver->online = watchdog_register(SBUS_TIMEOUT_MS);
  uart_subscribeFrame(port, 100000U, UART_FRAME_8E2, REMOTE_SBUS_FRAME_LENGTH, onRx, receiver);
}

void remote_sbus_update(remote_sbus_t *receiver) {
  if (!receiver || !receiver->online)
    debug_panic("SBUS invalid update");
  vTaskSuspendAll();
  if (receiver->online->status)
    decodeSbus(receiver);
  (void)xTaskResumeAll();
}
