#include "communication/communication.h"

#include "communication_internal.h"
#include <string.h>

#include "algorithm/crc.h"
#include "debug/log.h"

#define CAN_RX_BUDGET 8U

static void canOnRx(can_t bus, const can_frame_t *frame, uint32_t receivedAt_ms, void *context) {
  communication_t *link = context;
  if (bus != link->config.can.bus)
    return;
  if (frame->id > CAN_SFF_MASK)
    return;
  if (frame->length > 8U)
    return;
  uint32_t head = loadIndex(&link->input.can.head);
  if ((uint32_t)(head - loadIndex(&link->input.can.tail)) == COMMUNICATION_CAN_RX_CAPACITY) {
    countStat(&link->rawDropped);
    return;
  }
  size_t i = head % COMMUNICATION_CAN_RX_CAPACITY;
  link->input.can.frames[i].frame = *frame;
  link->input.can.frames[i].receivedAtMs = receivedAt_ms;
  storeIndex(&link->input.can.head, head + 1U);
}

void communication_canCreate(communication_t *link) {
  const communication_can_config_t *config = &link->config.can;
  if ((unsigned)config->bus >= CAN_COUNT)
    debug_panic("communication CAN config");
  if (config->receiveId > CAN_SFF_MASK)
    debug_panic("communication CAN config");
  if (!config->receiveMask)
    debug_panic("communication CAN config");
  if (config->receiveMask > CAN_SFF_MASK)
    debug_panic("communication CAN config");
  can_subscribe(config->bus, config->receiveId, config->receiveMask, canOnRx, link);
}

void communication_canReceive(communication_t *link) {
  for (size_t budget = 0; budget < CAN_RX_BUDGET; ++budget) {
    uint32_t tail = loadIndex(&link->input.can.tail);
    if (tail == loadIndex(&link->input.can.head))
      break;
    size_t i = tail % COMMUNICATION_CAN_RX_CAPACITY;
    const can_frame_t *frame = &link->input.can.frames[i].frame;
    communication_message_t message = {(uint16_t)frame->id, frame->data, frame->length,
                                       link->input.can.frames[i].receivedAtMs};
    communication_deliver(link, &message);
    storeIndex(&link->input.can.tail, tail + 1U);
  }
}

int communication_canSend(communication_t *link, uint16_t command, const void *data, size_t length) {
  can_frame_t frame = {.id = command, .length = (uint8_t)length};
  if (length) {
    memcpy(frame.data, data, length);
  }
  return can_send(link->config.can.bus, &frame);
}

#define UART_RX_BUDGET 128U

_Static_assert(COMMUNICATION_FRAME_MAX_SIZE <= UART_TX_MAX, "communication UART capacity");

/* 只由 communicationTx 使用，所有 UART 链路共用。 */
static uint8_t txFrame[COMMUNICATION_FRAME_MAX_SIZE];

static uint16_t read16(const uint8_t *data) { return (uint16_t)(data[0] | ((uint16_t)data[1] << 8)); }

static bool updateTransport(communication_t *link, uart_t port) {
  uint32_t dropped = uart_stats[port].dropped;
  uint32_t errors = uart_stats[port].errors;
  uint32_t failures = uart_stats[port].rx_arm_failures;
  bool changed = dropped != link->input.uart.dropped || errors != link->input.uart.errors ||
                 failures != link->input.uart.armFailures;
  link->input.uart.dropped = dropped;
  link->input.uart.errors = errors;
  link->input.uart.armFailures = failures;
  return changed;
}

static void uartOnRx(uart_t port, const uint8_t *data, uint16_t length, uint32_t receivedAt_ms, void *context) {
  communication_t *link = context;
  if (!length)
    return;
  uint32_t generation = loadIndex(&link->input.uart.generation);
  if (updateTransport(link, port)) {
    storeIndex(&link->input.uart.generation, generation + 1U);
    (void)__atomic_fetch_add(&link->rawDropped, length, __ATOMIC_RELAXED);
    return;
  }
  uint32_t head = loadIndex(&link->input.uart.head);
  uint32_t batchHead = loadIndex(&link->input.uart.batchHead);
  if (length > COMMUNICATION_UART_RX_CAPACITY - (uint32_t)(head - loadIndex(&link->input.uart.tail)) ||
      (uint32_t)(batchHead - loadIndex(&link->input.uart.batchTail)) == COMMUNICATION_UART_BATCH_CAPACITY) {
    /* 丢整批，并标记断点；旧代字节不得和新代字节拼接。 */
    storeIndex(&link->input.uart.generation, generation + 1U);
    (void)__atomic_fetch_add(&link->rawDropped, length, __ATOMIC_RELAXED);
    return;
  }
  size_t offset = head % COMMUNICATION_UART_RX_CAPACITY;
  size_t first = COMMUNICATION_UART_RX_CAPACITY - offset;
  if (first > length) {
    first = length;
  }
  memcpy(link->input.uart.bytes + offset, data, first);
  if (length > first) {
    memcpy(link->input.uart.bytes, data + first, length - first);
  }
  size_t i = batchHead % COMMUNICATION_UART_BATCH_CAPACITY;
  link->input.uart.batches[i].begin = head;
  link->input.uart.batches[i].end = head + length;
  link->input.uart.batches[i].receivedAtMs = receivedAt_ms;
  link->input.uart.batches[i].generation = generation;
  storeIndex(&link->input.uart.head, head + length);
  storeIndex(&link->input.uart.batchHead, batchHead + 1U);
}

void communication_uartCreate(communication_t *link, uint8_t sof) {
  const communication_uart_config_t *config = &link->config.uart;
  if ((config->port != UART_1 && config->port != UART_2))
    debug_panic("communication UART config");
  if (!config->gapMs)
    debug_panic("communication UART config");
  if (config->gapMs > INT32_MAX)
    debug_panic("communication UART config");
  link->input.uart.sof = sof;
  (void)updateTransport(link, config->port);
  uart_subscribe(config->port, uartOnRx, link);
}

static void reset(communication_t *link) {
  link->input.uart.buffered = 0;
  link->input.uart.hasBatch = false;
  countStat(&link->stats.rxResets);
}

static void discard(communication_t *link, size_t length) {
  link->input.uart.buffered -= length;
  memmove(link->input.uart.buffer, link->input.uart.buffer + length, link->input.uart.buffered);
}

static void parse(communication_t *link, uint32_t receivedAt_ms) {
  uint8_t *buffer = link->input.uart.buffer;
  while (link->input.uart.buffered) {
    if (buffer[0] != link->input.uart.sof) {
      discard(link, 1U);
      continue;
    }
    if (link->input.uart.buffered < 3U)
      return;
    size_t length = read16(buffer + 1);
    if (length > COMMUNICATION_PAYLOAD_MAX_SIZE) {
      countStat(&link->stats.rxLengthErrors);
      discard(link, 1U);
      continue;
    }
    if (link->input.uart.buffered < 5U)
      return;
    if (crc_crc8(buffer, 4U, CRC8_INIT) != buffer[4]) {
      countStat(&link->stats.rxHeaderErrors);
      discard(link, 1U);
      continue;
    }
    size_t total = length + 9U;
    if (link->input.uart.buffered < total)
      return;
    if (crc_crc16(buffer, total - 2U, CRC16_INIT) != read16(buffer + total - 2U)) {
      countStat(&link->stats.rxCrcErrors);
      discard(link, 1U);
      continue;
    }
    /* UART 传输任务可在 CRC 计算期间标记断流；不发布已知跨断点的候选帧。 */
    if (link->input.uart.parseGeneration != loadIndex(&link->input.uart.generation))
      return;
    communication_message_t message = {read16(buffer + 5), buffer + 7, length, receivedAt_ms};
    communication_deliver(link, &message);
    discard(link, total);
  }
}

void communication_uartReceive(communication_t *link) {
  size_t bytes = 0;
  size_t batches = 0;
  while (bytes < UART_RX_BUDGET && batches < COMMUNICATION_UART_BATCH_CAPACITY) {
    uint32_t generation = loadIndex(&link->input.uart.generation);
    if (generation != link->input.uart.parseGeneration) {
      reset(link);
      link->input.uart.parseGeneration = generation;
    }
    uint32_t batchTail = loadIndex(&link->input.uart.batchTail);
    if (batchTail == loadIndex(&link->input.uart.batchHead))
      break;
    size_t i = batchTail % COMMUNICATION_UART_BATCH_CAPACITY;
    uint32_t tail = loadIndex(&link->input.uart.tail);
    uint32_t end = link->input.uart.batches[i].end;
    if (link->input.uart.batches[i].generation != generation) {
      storeIndex(&link->input.uart.tail, end);
      storeIndex(&link->input.uart.batchTail, batchTail + 1U);
      ++batches;
      continue;
    }
    uint32_t receivedAt_ms = link->input.uart.batches[i].receivedAtMs;
    if (tail == link->input.uart.batches[i].begin) {
      if (link->input.uart.hasBatch &&
          (uint32_t)(receivedAt_ms - link->input.uart.lastBatchMs) >= link->config.uart.gapMs) {
        reset(link);
      }
      link->input.uart.hasBatch = true;
      link->input.uart.lastBatchMs = receivedAt_ms;
    }
    while (tail != end && bytes < UART_RX_BUDGET) {
      if (generation != loadIndex(&link->input.uart.generation))
        break;
      link->input.uart.buffer[link->input.uart.buffered++] =
          link->input.uart.bytes[tail % COMMUNICATION_UART_RX_CAPACITY];
      ++tail;
      ++bytes;
      parse(link, receivedAt_ms);
    }
    storeIndex(&link->input.uart.tail, tail);
    if (tail == end) {
      storeIndex(&link->input.uart.batchTail, batchTail + 1U);
      ++batches;
    }
  }
}

int communication_uartSend(communication_t *link, uint16_t command, const void *data, size_t length) {
  txFrame[0] = link->input.uart.sof;
  txFrame[1] = (uint8_t)length;
  txFrame[2] = (uint8_t)(length >> 8);
  txFrame[3] = link->input.uart.sequence;
  txFrame[4] = crc_crc8(txFrame, 4U, CRC8_INIT);
  txFrame[5] = (uint8_t)command;
  txFrame[6] = (uint8_t)(command >> 8);
  if (length) {
    memcpy(txFrame + 7, data, length);
  }
  size_t total = length + 9U;
  uint16_t crc = crc_crc16(txFrame, total - 2U, CRC16_INIT);
  txFrame[total - 2U] = (uint8_t)crc;
  txFrame[total - 1U] = (uint8_t)(crc >> 8);
  int result = uart_write(link->config.uart.port, txFrame, (uint16_t)total);
  if (result == 0) {
    ++link->input.uart.sequence;
  }
  return result;
}
