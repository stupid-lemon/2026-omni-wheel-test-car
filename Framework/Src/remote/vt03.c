#include "remote/vt03.h"

#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

#include "algorithm/crc.h"

#define VT03_FRAME_LENGTH 21U

volatile remote_vt03_t remote_vt03;

static uint16_t read16(const uint8_t *data) { return (uint16_t)(data[0] | ((uint16_t)data[1] << 8)); }

static remote_vt03_t decodeVt03(const uint8_t *frame) {
  remote_vt03_t value = {0};
  for (unsigned i = 0; i < 4; ++i) {
    unsigned bit = i * 11U;
    unsigned byte = 2U + bit / 8U;
    uint32_t bits = (uint32_t)frame[byte] | ((uint32_t)frame[byte + 1U] << 8) | ((uint32_t)frame[byte + 2U] << 16);
    int32_t raw = (int32_t)((bits >> (bit % 8U)) & 0x7FFU);
    float channel = (raw - 1024) / 660.0f;
    if (channel < -1.0f) {
      value.channel[i] = -1.0f;
    } else if (channel > 1.0f) {
      value.channel[i] = 1.0f;
    } else {
      value.channel[i] = channel;
    }
  }
  value.mode = (frame[7] >> 4) & 3U;
  value.pause = (frame[7] & 0x40U) != 0;
  value.fn1 = (frame[7] & 0x80U) != 0;
  value.fn2 = (frame[8] & 1U) != 0;
  value.wheel = (read16(frame + 8) >> 1) & 0x7FFU;
  value.trigger = (frame[9] & 0x10U) != 0;
  value.input.mouseX = (int16_t)read16(frame + 10);
  value.input.mouseY = (int16_t)read16(frame + 12);
  value.input.mouseZ = (int16_t)read16(frame + 14);
  value.input.mouseLeft = frame[16] & 3U;
  value.input.mouseRight = (frame[16] >> 2) & 3U;
  value.mouseMiddle = (frame[16] >> 4) & 3U;
  value.input.keyboard = read16(frame + 17);
  return value;
}

static void discard(remote_buffer_t *buffer, size_t count) {
  buffer->length -= count;
  memmove(buffer->data, buffer->data + count, buffer->length);
}

static void receive(remote_buffer_t *buffer, uint8_t byte) {
  buffer->data[buffer->length++] = byte;
  while (buffer->length) {
    if (buffer->data[0] != 0xA9U) {
      discard(buffer, 1);
      continue;
    }
    if (buffer->length < 2U)
      break;
    if (buffer->data[1] != 0x53U) {
      discard(buffer, 1);
      continue;
    }
    if (buffer->length < VT03_FRAME_LENGTH)
      break;
    if (crc_crc16(buffer->data, VT03_FRAME_LENGTH - 2U, CRC16_INIT) != read16(buffer->data + VT03_FRAME_LENGTH - 2U)) {
      discard(buffer, 1);
      continue;
    }
    remote_vt03_t decoded = decodeVt03(buffer->data);
    buffer->length = 0;
    vTaskSuspendAll();
    remote_vt03 = decoded;
    remote_markReceived(REMOTE_STATUS_ONLINE);
    (void)xTaskResumeAll();
    return;
  }
}
const remote_protocol_t remote_vt03_protocol = {
    .receive = receive,
};
