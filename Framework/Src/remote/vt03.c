#include "remote/vt03.h"

#include "debug/panic.h"

#include "FreeRTOS.h"
#include "task.h"

#include "keyboard_decode.h"

#include <string.h>

#include "algorithm/encode.h"
#include "algorithm/crc.h"

#define VT03_TIMEOUT_MS 100U

static void decodeVt03(remote_vt03_t *receiver) {
  const uint8_t *frame = receiver->frame;
  for (unsigned i = 0; i < 4; ++i) {
    unsigned bit = i * 11U;
    unsigned byte = 2U + bit / 8U;
    uint32_t bits = (uint32_t)frame[byte] | ((uint32_t)frame[byte + 1U] << 8) | ((uint32_t)frame[byte + 2U] << 16);
    int32_t raw = (int32_t)((bits >> (bit % 8U)) & 0x7FFU);
    float channel = (raw - 1024) / 660.0f;
    if (channel < -1.0f) {
      receiver->channel[i] = -1.0f;
    } else if (channel > 1.0f) {
      receiver->channel[i] = 1.0f;
    } else {
      receiver->channel[i] = channel;
    }
  }
  receiver->mode = (frame[7] >> 4) & 3U;
  receiver->pause = (frame[7] & 0x40U) != 0;
  receiver->fn1 = (frame[7] & 0x80U) != 0;
  receiver->fn2 = (frame[8] & 1U) != 0;
  receiver->wheel = (encode_readU16Le(frame + 8) >> 1) & 0x7FFU;
  receiver->trigger = (frame[9] & 0x10U) != 0;
  receiver->mouseX = encode_readI16Le(frame + 10);
  receiver->mouseY = encode_readI16Le(frame + 12);
  receiver->mouseZ = encode_readI16Le(frame + 14);
  receiver->mouseLeft = (frame[16] & 3U) != 0;
  receiver->mouseRight = ((frame[16] >> 2) & 3U) != 0;
  receiver->mouseMiddle = (frame[16] >> 4) & 3U;
  receiver->keyboard = decodeKeyboard(encode_readU16Le(frame + 17));
}

static int isFrameValid(const uint8_t *data) {
  return data[0] == 0xA9U && data[1] == 0x53U &&
         crc_crc16(data, REMOTE_VT03_FRAME_LENGTH - 2U, CRC16_INIT) ==
             encode_readU16Le(data + REMOTE_VT03_FRAME_LENGTH - 2U);
}

static void onRx(uart_t port, const uint8_t *data, uint16_t length, uint32_t receivedAt_ms, void *context) {
  (void)port;
  (void)length;
  if (!isFrameValid(data))
    return;
  remote_vt03_t *receiver = context;

  vTaskSuspendAll();
  memcpy(receiver->frame, data, sizeof(receiver->frame));
  watchdog_feed(receiver->online, receivedAt_ms);
  (void)xTaskResumeAll();
}

void remote_vt03_create(remote_vt03_t *receiver, uart_t port) {
  if (!receiver || receiver->online || (unsigned)port >= UART_COUNT)
    debug_panic("VT03 invalid create");
  receiver->online = watchdog_register(VT03_TIMEOUT_MS);
  uart_subscribeFrame(port, 921600U, UART_FRAME_8N1, REMOTE_VT03_FRAME_LENGTH, onRx, receiver);
}

void remote_vt03_update(remote_vt03_t *receiver) {
  if (!receiver || !receiver->online)
    debug_panic("VT03 invalid update");
  vTaskSuspendAll();
  if (receiver->online->status)
    decodeVt03(receiver);
  (void)xTaskResumeAll();
}
