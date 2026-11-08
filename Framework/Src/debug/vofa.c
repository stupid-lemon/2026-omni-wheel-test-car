#include "debug/vofa.h"

#include "SEGGER_RTT.h"
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "debug/log.h"

/* JustFloat 使用小端 IEEE 754 float 数组与 00 00 80 7F 帧尾。
 * RTT 通道 1 使用 2048 B 静态环形缓冲，非阻塞 SKIP 整帧丢弃。 */
#define VOFA_RTT_CHANNEL 1U
#define VOFA_RTT_BUFFER_SIZE 2048U
#define VOFA_FLOAT_SIZE 4U

static char upBuffer[VOFA_RTT_BUFFER_SIZE];
static uint8_t frameBuffer[(VOFA_MAX_CHANNELS + 1U) * VOFA_FLOAT_SIZE];
static bool initialized;

void vofa_init(void) {
  if (initialized)
    debug_panic("VOFA already initialized");
  if (SEGGER_RTT_ConfigUpBuffer(VOFA_RTT_CHANNEL, "VOFA", upBuffer, sizeof(upBuffer), SEGGER_RTT_MODE_NO_BLOCK_SKIP) !=
      0)
    debug_panic("VOFA RTT channel init failed");

  initialized = true;
}

int vofa_send(const float *values, size_t count) {
  if (!initialized || !values)
    debug_panic("VOFA invalid send");
  if (count == 0U || count > VOFA_MAX_CHANNELS)
    debug_panic("VOFA invalid send");

  /* 将调用方通道值编码为小端浮点位模式。 */
  for (size_t i = 0; i < count; ++i) {
    uint32_t bits;
    memcpy(&bits, &values[i], sizeof(bits));
    for (size_t byte = 0; byte < VOFA_FLOAT_SIZE; ++byte) {
      frameBuffer[i * VOFA_FLOAT_SIZE + byte] = (uint8_t)(bits >> (byte * 8U));
    }
  }

  /* 添加协议帧尾后一次提交，RTT 无空间时丢弃整帧。 */
  size_t tail = count * VOFA_FLOAT_SIZE;
  frameBuffer[tail] = 0x00U;
  frameBuffer[tail + 1U] = 0x00U;
  frameBuffer[tail + 2U] = 0x80U;
  frameBuffer[tail + 3U] = 0x7FU;
  size_t length = tail + VOFA_FLOAT_SIZE;
  return SEGGER_RTT_Write(VOFA_RTT_CHANNEL, frameBuffer, (unsigned)length) == length ? 0 : -1;
}
