#include "remote/sbus.h"

#include "debug/panic.h"
#include "algorithm/tools.h"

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

static float decodeChannel(const uint8_t *data, unsigned index) {
  unsigned bit = index * 11U;
  unsigned byte = 1U + bit / 8U;
  uint32_t bits = (uint32_t)data[byte] | ((uint32_t)data[byte + 1U] << 8) | ((uint32_t)data[byte + 2U] << 16);
  uint16_t value = (uint16_t)((bits >> (bit % 8U)) & SBUS_CHANNEL_MASK);
  return normalizeSymmetric(value, REMOTE_SBUS_CHANNEL_CENTER, REMOTE_SBUS_CHANNEL_HALF_RANGE);
}

static void decodeSbus(remote_sbus_t *receiver) {
  const uint8_t *data = receiver->frame;
  receiver->channel1 = decodeChannel(data, 0U);
  receiver->channel2 = decodeChannel(data, 1U);
  receiver->channel3 = decodeChannel(data, 2U);
  receiver->channel4 = decodeChannel(data, 3U);
  receiver->channel5 = decodeChannel(data, 4U);
  receiver->channel6 = decodeChannel(data, 5U);
  receiver->channel7 = decodeChannel(data, 6U);
  receiver->channel8 = decodeChannel(data, 7U);
  receiver->channel9 = decodeChannel(data, 8U);
  receiver->channel10 = decodeChannel(data, 9U);
  receiver->channel11 = decodeChannel(data, 10U);
  receiver->channel12 = decodeChannel(data, 11U);
  receiver->channel13 = decodeChannel(data, 12U);
  receiver->channel14 = decodeChannel(data, 13U);
  receiver->channel15 = decodeChannel(data, 14U);
  receiver->channel16 = decodeChannel(data, 15U);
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
