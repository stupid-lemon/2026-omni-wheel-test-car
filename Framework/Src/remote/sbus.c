#include "remote/sbus.h"

#include "FreeRTOS.h"
#include "task.h"
#include <stddef.h>
#include <string.h>

#define SBUS_FRAME_LENGTH 25U
#define SBUS_CHANNEL_MASK 0x07FFU

volatile remote_sbus_t remote_sbus;

static bool decodeSbus(const uint8_t *data, remote_sbus_t *out) {
  if (data[0] != 0x0FU)
    return false;
  if (data[24] != 0x00U)
    return false;
  if ((data[23] & 0xF0U) != 0U)
    return false;
  remote_sbus_t result;
  for (unsigned i = 0; i < 16; ++i) {
    unsigned bit = i * 11U;
    unsigned byte = 1U + bit / 8U;
    uint32_t bits = (uint32_t)data[byte] | ((uint32_t)data[byte + 1U] << 8) | ((uint32_t)data[byte + 2U] << 16);
    uint16_t value = (uint16_t)((bits >> (bit % 8U)) & SBUS_CHANNEL_MASK);
    if (value <= REMOTE_SBUS_CHANNEL_MIN) {
      result.channel[i] = -1.0f;
    } else if (value >= REMOTE_SBUS_CHANNEL_MAX) {
      result.channel[i] = 1.0f;
    } else if (value < REMOTE_SBUS_CHANNEL_CENTER) {
      result.channel[i] = ((int32_t)value - REMOTE_SBUS_CHANNEL_CENTER) / REMOTE_SBUS_CHANNEL_LOW_RANGE;
    } else {
      result.channel[i] = ((int32_t)value - REMOTE_SBUS_CHANNEL_CENTER) / REMOTE_SBUS_CHANNEL_HIGH_RANGE;
    }
  }
  result.channel17 = (data[23] & 0x01U) != 0;
  result.channel18 = (data[23] & 0x02U) != 0;
  *out = result;
  return true;
}

static void receive(remote_buffer_t *buffer, uint8_t byte) {
  if (!buffer->length && byte != 0x0FU)
    return;
  buffer->data[buffer->length++] = byte;
  if (buffer->length < SBUS_FRAME_LENGTH)
    return;
  remote_sbus_t decoded;
  if (decodeSbus(buffer->data, &decoded)) {
    buffer->length = 0;
    remote_status_t status = (buffer->data[23] & 0x08U)   ? REMOTE_STATUS_FAILSAFE
                             : (buffer->data[23] & 0x04U) ? REMOTE_STATUS_FRAME_LOST
                                                          : REMOTE_STATUS_ONLINE;
    vTaskSuspendAll();
    remote_sbus = decoded;
    remote_markReceived(status);
    (void)xTaskResumeAll();
  } else {
    size_t next = 1;
    while (next < SBUS_FRAME_LENGTH && buffer->data[next] != 0x0FU) {
      ++next;
    }
    buffer->length = SBUS_FRAME_LENGTH - next;
    memmove(buffer->data, buffer->data + next, buffer->length);
  }
}
const remote_protocol_t remote_sbus_protocol = {
    .receive = receive,
};
