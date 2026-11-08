#include "remote/dbus.h"

#include "FreeRTOS.h"
#include "task.h"
#include <stddef.h>
#include <string.h>

#define DBUS_FRAME_LENGTH 18U
#define DBUS_CHANNEL_MASK 0x07FFU
#define DBUS_KEY_PRESSED(keys, bit) (((keys) & (1U << (bit))) != 0U)

volatile remote_dbus_t remote_dbus;

static unsigned consecutive;

static void reset(void) { consecutive = 0; }

static uint16_t little16(const uint8_t *data) { return (uint16_t)(data[0] | ((uint16_t)data[1] << 8)); }

static int16_t signed16(const uint8_t *data) {
  uint16_t raw = little16(data);
  int32_t value = raw >= 0x8000U ? (int32_t)raw - 65536 : (int32_t)raw;
  return (int16_t)value;
}

static float normalize(uint16_t value) {
  if (value <= REMOTE_DBUS_CHANNEL_MIN)
    return -1.0f;
  if (value >= REMOTE_DBUS_CHANNEL_MAX)
    return 1.0f;
  else
    return ((int32_t)value - REMOTE_DBUS_CHANNEL_CENTER) / REMOTE_DBUS_CHANNEL_HALF_RANGE;
}

static bool decodeDbus(const uint8_t *data, remote_dbus_t *out) {
  remote_dbus_t result;
  uint16_t channel[4] = {
      ((uint16_t)data[0] | ((uint16_t)data[1] << 8)) & DBUS_CHANNEL_MASK,
      (((uint16_t)data[1] >> 3) | ((uint16_t)data[2] << 5)) & DBUS_CHANNEL_MASK,
      (((uint16_t)data[2] >> 6) | ((uint16_t)data[3] << 2) | ((uint16_t)data[4] << 10)) & DBUS_CHANNEL_MASK,
      (((uint16_t)data[4] >> 1) | ((uint16_t)data[5] << 7)) & DBUS_CHANNEL_MASK,
  };
  uint8_t switches[REMOTE_DBUS_SWITCH_COUNT] = {
      [REMOTE_DBUS_SWITCH_L] = (data[5] >> 6) & 0x03U,
      [REMOTE_DBUS_SWITCH_R] = (data[5] >> 4) & 0x03U,
  };
  uint16_t wheel = little16(&data[16]);
  for (unsigned i = 0; i < 4; ++i) {
    if (channel[i] < REMOTE_DBUS_CHANNEL_MIN || channel[i] > REMOTE_DBUS_CHANNEL_MAX)
      return false;
    result.channel[i] = normalize(channel[i]);
  }
  if (!switches[0])
    return false;
  if (!switches[1])
    return false;
  if (data[12] > 1U)
    return false;
  if (data[13] > 1U)
    return false;
  if (wheel > DBUS_CHANNEL_MASK)
    return false;
  for (unsigned i = 0; i < REMOTE_DBUS_SWITCH_COUNT; ++i) {
    if (switches[i] == 1U) {
      result.switchPosition[i] = REMOTE_DBUS_SWITCH_UP;
    } else if (switches[i] == 2U) {
      result.switchPosition[i] = REMOTE_DBUS_SWITCH_DOWN;
    } else {
      result.switchPosition[i] = REMOTE_DBUS_SWITCH_MIDDLE;
    }
  }
  result.mouseX = signed16(&data[6]);
  result.mouseY = signed16(&data[8]);
  result.mouseZ = signed16(&data[10]);
  result.mouseLeft = data[12] != 0;
  result.mouseRight = data[13] != 0;
  uint16_t keys = little16(&data[14]);
  result.keyboard = (remote_dbus_keys_t){
      .w = DBUS_KEY_PRESSED(keys, 0),
      .s = DBUS_KEY_PRESSED(keys, 1),
      .a = DBUS_KEY_PRESSED(keys, 2),
      .d = DBUS_KEY_PRESSED(keys, 3),
      .shift = DBUS_KEY_PRESSED(keys, 4),
      .ctrl = DBUS_KEY_PRESSED(keys, 5),
      .q = DBUS_KEY_PRESSED(keys, 6),
      .e = DBUS_KEY_PRESSED(keys, 7),
      .r = DBUS_KEY_PRESSED(keys, 8),
      .f = DBUS_KEY_PRESSED(keys, 9),
      .g = DBUS_KEY_PRESSED(keys, 10),
      .z = DBUS_KEY_PRESSED(keys, 11),
      .x = DBUS_KEY_PRESSED(keys, 12),
      .c = DBUS_KEY_PRESSED(keys, 13),
      .v = DBUS_KEY_PRESSED(keys, 14),
      .b = DBUS_KEY_PRESSED(keys, 15),
  };
  result.wheel = wheel ? normalize(wheel) : 0.0f;
  *out = result;
  return true;
}

static void receive(remote_buffer_t *buffer, uint8_t byte) {
  buffer->data[buffer->length++] = byte;
  if (buffer->length < DBUS_FRAME_LENGTH)
    return;
  remote_dbus_t decoded;
  if (decodeDbus(buffer->data, &decoded)) {
    buffer->length = 0;
    if (consecutive < 2U) {
      ++consecutive;
    }
    if (consecutive >= 2U) {
      vTaskSuspendAll();
      remote_dbus = decoded;
      remote_markReceived(REMOTE_STATUS_ONLINE);
      (void)xTaskResumeAll();
    }
  } else {
    memmove(buffer->data, buffer->data + 1, DBUS_FRAME_LENGTH - 1U);
    buffer->length = DBUS_FRAME_LENGTH - 1U;
    consecutive = 0;
  }
}
const remote_protocol_t remote_dbus_protocol = {
    .reset = reset,
    .receive = receive,
};
