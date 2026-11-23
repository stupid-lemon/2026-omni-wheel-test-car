#include "remote/dbus.h"

#include "debug/panic.h"

#include "FreeRTOS.h"
#include "task.h"

#include "keyboard_decode.h"

#include <stddef.h>
#include <string.h>

#include "algorithm/encode.h"

#define DBUS_CHANNEL_MASK 0x07FFU

#define DBUS_TIMEOUT_MS 100U

static float normalize(uint16_t value) {
  if (value <= REMOTE_DBUS_CHANNEL_MIN)
    return -1.0f;
  if (value >= REMOTE_DBUS_CHANNEL_MAX)
    return 1.0f;
  else
    return ((int32_t)value - REMOTE_DBUS_CHANNEL_CENTER) / REMOTE_DBUS_CHANNEL_HALF_RANGE;
}

static remote_triswitch_t decodeSwitch(uint8_t value) {
  if (value == 1U)
    return REMOTE_TRISWITCH_UP;
  if (value == 2U)
    return REMOTE_TRISWITCH_DOWN;
  return REMOTE_TRISWITCH_MIDDLE;
}

static void unpackChannels(const uint8_t *data, uint16_t channel[4]) {
  channel[0] = encode_readU16Le(data) & DBUS_CHANNEL_MASK;
  channel[1] = (((uint16_t)data[1] >> 3) | ((uint16_t)data[2] << 5)) & DBUS_CHANNEL_MASK;
  channel[2] = (((uint16_t)data[2] >> 6) | ((uint16_t)data[3] << 2) | ((uint16_t)data[4] << 10)) & DBUS_CHANNEL_MASK;
  channel[3] = (((uint16_t)data[4] >> 1) | ((uint16_t)data[5] << 7)) & DBUS_CHANNEL_MASK;
}

static int isFrameValid(const uint8_t *data) {
  uint16_t channel[4];
  unpackChannels(data, channel);
  uint8_t triswitchL = (data[5] >> 6) & 0x03U;
  uint8_t triswitchR = (data[5] >> 4) & 0x03U;
  uint16_t wheel = encode_readU16Le(&data[16]);
  for (unsigned i = 0; i < 4; ++i) {
    if (channel[i] < REMOTE_DBUS_CHANNEL_MIN || channel[i] > REMOTE_DBUS_CHANNEL_MAX)
      return 0;
  }
  if (!triswitchL || !triswitchR)
    return 0;
  if (data[12] > 1U)
    return 0;
  if (data[13] > 1U)
    return 0;
  if (wheel > DBUS_CHANNEL_MASK)
    return 0;
  return 1;
}

static void decodeDbus(remote_dbus_t *receiver) {
  const uint8_t *data = receiver->frame;
  uint16_t channel[4];
  unpackChannels(data, channel);
  uint8_t triswitchL = (data[5] >> 6) & 0x03U;
  uint8_t triswitchR = (data[5] >> 4) & 0x03U;
  uint16_t wheel = encode_readU16Le(&data[16]);
  for (unsigned i = 0; i < 4; ++i) {
    receiver->channel[i] = normalize(channel[i]);
  }
  receiver->triswitchL = decodeSwitch(triswitchL);
  receiver->triswitchR = decodeSwitch(triswitchR);
  receiver->mouseX = encode_readI16Le(&data[6]);
  receiver->mouseY = encode_readI16Le(&data[8]);
  receiver->mouseZ = encode_readI16Le(&data[10]);
  receiver->mouseLeft = data[12] != 0;
  receiver->mouseRight = data[13] != 0;
  receiver->keyboard = decodeKeyboard(encode_readU16Le(&data[14]));
  receiver->wheel = wheel ? normalize(wheel) : 0.0f;
}

static void onRx(uart_t port, const uint8_t *data, uint16_t length, uint32_t receivedAt_ms, void *context) {
  (void)port;
  (void)length;
  if (!isFrameValid(data))
    return;
  remote_dbus_t *receiver = context;

  vTaskSuspendAll();
  memcpy(receiver->frame, data, sizeof(receiver->frame));
  watchdog_feed(receiver->online, receivedAt_ms);
  (void)xTaskResumeAll();
}

void remote_dbus_create(remote_dbus_t *receiver, uart_t port) {
  if (!receiver || receiver->online || (unsigned)port >= UART_COUNT)
    debug_panic("DBUS invalid create");
  receiver->online = watchdog_register(DBUS_TIMEOUT_MS);
  uart_subscribeFrame(port, 100000U, UART_FRAME_8E2, REMOTE_DBUS_FRAME_LENGTH, onRx, receiver);
}

void remote_dbus_update(remote_dbus_t *receiver) {
  if (!receiver || !receiver->online)
    debug_panic("DBUS invalid update");
  vTaskSuspendAll();
  if (receiver->online->status)
    decodeDbus(receiver);
  (void)xTaskResumeAll();
}
