#include "algorithm/ringbuffer.h"

#include <string.h>

#include "core/panic.h"

/* data/size 创建后不变；生产者独占 head/dropped，消费者独占 tail。
 * 索引为 [0, size) 的无符号值，差值与 size-1 相与得到环上距离。 */
static size_t getUsedBytes(const ringbuffer_t *buffer) { return (buffer->head - buffer->tail) & (buffer->size - 1U); }

void ringbuffer_create(ringbuffer_t *buffer, uint8_t *storage, size_t size) {
  if (!buffer || !storage || size < 2U)
    panic("RingBuffer invalid storage");
  if (size & (size - 1U))
    panic("RingBuffer invalid storage");
  buffer->data = storage;
  buffer->size = size;
  buffer->head = 0;
  buffer->tail = 0;
  buffer->dropped = 0;
}

size_t ringbuffer_write(ringbuffer_t *buffer, const uint8_t *src, size_t length) {
  if (!buffer || !src)
    panic("RingBuffer invalid write");
  if (!length)
    return 0;

  size_t head = buffer->head;
  size_t space = buffer->size - 1U - getUsedBytes(buffer);
  size_t count = length < space ? length : space;
  if (!count) {
    buffer->dropped += (uint32_t)length;
    return 0;
  }

  size_t first = buffer->size - head;
  if (first > count) {
    first = count;
  }
  memcpy(&buffer->data[head], src, first);
  if (count > first) {
    memcpy(buffer->data, src + first, count - first);
  }

  buffer->head = (head + count) & (buffer->size - 1U);
  if (count < length) {
    buffer->dropped += (uint32_t)(length - count);
  }
  return count;
}

size_t ringbuffer_read(ringbuffer_t *buffer, uint8_t *dst, size_t capacity) {
  size_t count = ringbuffer_peek(buffer, dst, capacity);
  if (count) {
    buffer->tail = (buffer->tail + count) & (buffer->size - 1U);
  }
  return count;
}

size_t ringbuffer_peek(const ringbuffer_t *buffer, uint8_t *dst, size_t capacity) {
  if (!buffer || !dst)
    panic("RingBuffer invalid read");
  if (!capacity)
    return 0;

  size_t tail = buffer->tail;
  size_t count = getUsedBytes(buffer);
  if (count > capacity) {
    count = capacity;
  }
  if (!count)
    return 0;

  size_t first = buffer->size - tail;
  if (first > count) {
    first = count;
  }
  memcpy(dst, &buffer->data[tail], first);
  if (count > first) {
    memcpy(dst + first, buffer->data, count - first);
  }
  return count;
}

size_t ringbuffer_clear(ringbuffer_t *buffer) {
  if (!buffer)
    panic("RingBuffer invalid clear");
  size_t head = buffer->head;
  size_t count = (head - buffer->tail) & (buffer->size - 1U);
  buffer->tail = head;
  return count;
}
