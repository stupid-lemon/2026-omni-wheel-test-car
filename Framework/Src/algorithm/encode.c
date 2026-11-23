#include "algorithm/encode.h"

#include <string.h>

#include "core/panic.h"

_Static_assert(sizeof(float) == sizeof(uint32_t), "encode requires binary32 float storage");

uint16_t encode_readU16Be(const uint8_t *bytes) {
  if (!bytes)
    panic("encode read null");
  uint16_t value = 0;
  for (unsigned i = 0; i < 2U; ++i) {
    value = (uint16_t)((value << 8) | bytes[i]);
  }
  return value;
}

void encode_writeU16Be(uint8_t *bytes, uint16_t value) {
  if (!bytes)
    panic("encode write null");
  for (unsigned i = 0; i < 2U; ++i) {
    bytes[i] = (uint8_t)(value >> (8U * (1U - i)));
  }
}

int16_t encode_readI16Be(const uint8_t *bytes) {
  uint16_t value = encode_readU16Be(bytes);
  if (value <= INT16_MAX)
    return (int16_t)value;
  else
    return (int16_t)(-1 - (int16_t)(UINT16_MAX - value));
}

void encode_writeI16Be(uint8_t *bytes, int16_t value) {
  encode_writeU16Be(bytes, (uint16_t)value);
}

uint16_t encode_readU16Le(const uint8_t *bytes) {
  if (!bytes)
    panic("encode read null");
  uint16_t value = 0;
  for (unsigned i = 0; i < 2U; ++i) {
    value |= (uint16_t)((uint16_t)bytes[i] << (8U * i));
  }
  return value;
}

void encode_writeU16Le(uint8_t *bytes, uint16_t value) {
  if (!bytes)
    panic("encode write null");
  for (unsigned i = 0; i < 2U; ++i) {
    bytes[i] = (uint8_t)(value >> (8U * i));
  }
}

int16_t encode_readI16Le(const uint8_t *bytes) {
  uint16_t value = encode_readU16Le(bytes);
  if (value <= INT16_MAX)
    return (int16_t)value;
  else
    return (int16_t)(-1 - (int16_t)(UINT16_MAX - value));
}

void encode_writeI16Le(uint8_t *bytes, int16_t value) {
  encode_writeU16Le(bytes, (uint16_t)value);
}

uint32_t encode_readU32Be(const uint8_t *bytes) {
  if (!bytes)
    panic("encode read null");
  uint32_t value = 0;
  for (unsigned i = 0; i < 4U; ++i) {
    value = (uint32_t)((value << 8) | bytes[i]);
  }
  return value;
}

void encode_writeU32Be(uint8_t *bytes, uint32_t value) {
  if (!bytes)
    panic("encode write null");
  for (unsigned i = 0; i < 4U; ++i) {
    bytes[i] = (uint8_t)(value >> (8U * (3U - i)));
  }
}

int32_t encode_readI32Be(const uint8_t *bytes) {
  uint32_t value = encode_readU32Be(bytes);
  if (value <= INT32_MAX)
    return (int32_t)value;
  else
    return (int32_t)(-1 - (int32_t)(UINT32_MAX - value));
}

void encode_writeI32Be(uint8_t *bytes, int32_t value) {
  encode_writeU32Be(bytes, (uint32_t)value);
}

uint32_t encode_readU32Le(const uint8_t *bytes) {
  if (!bytes)
    panic("encode read null");
  uint32_t value = 0;
  for (unsigned i = 0; i < 4U; ++i) {
    value |= (uint32_t)((uint32_t)bytes[i] << (8U * i));
  }
  return value;
}

void encode_writeU32Le(uint8_t *bytes, uint32_t value) {
  if (!bytes)
    panic("encode write null");
  for (unsigned i = 0; i < 4U; ++i) {
    bytes[i] = (uint8_t)(value >> (8U * i));
  }
}

int32_t encode_readI32Le(const uint8_t *bytes) {
  uint32_t value = encode_readU32Le(bytes);
  if (value <= INT32_MAX)
    return (int32_t)value;
  else
    return (int32_t)(-1 - (int32_t)(UINT32_MAX - value));
}

void encode_writeI32Le(uint8_t *bytes, int32_t value) {
  encode_writeU32Le(bytes, (uint32_t)value);
}

uint64_t encode_readU64Be(const uint8_t *bytes) {
  if (!bytes)
    panic("encode read null");
  uint64_t value = 0;
  for (unsigned i = 0; i < 8U; ++i) {
    value = (uint64_t)((value << 8) | bytes[i]);
  }
  return value;
}

void encode_writeU64Be(uint8_t *bytes, uint64_t value) {
  if (!bytes)
    panic("encode write null");
  for (unsigned i = 0; i < 8U; ++i) {
    bytes[i] = (uint8_t)(value >> (8U * (7U - i)));
  }
}

int64_t encode_readI64Be(const uint8_t *bytes) {
  uint64_t value = encode_readU64Be(bytes);
  if (value <= INT64_MAX)
    return (int64_t)value;
  else
    return (int64_t)(-1 - (int64_t)(UINT64_MAX - value));
}

void encode_writeI64Be(uint8_t *bytes, int64_t value) {
  encode_writeU64Be(bytes, (uint64_t)value);
}

uint64_t encode_readU64Le(const uint8_t *bytes) {
  if (!bytes)
    panic("encode read null");
  uint64_t value = 0;
  for (unsigned i = 0; i < 8U; ++i) {
    value |= (uint64_t)((uint64_t)bytes[i] << (8U * i));
  }
  return value;
}

void encode_writeU64Le(uint8_t *bytes, uint64_t value) {
  if (!bytes)
    panic("encode write null");
  for (unsigned i = 0; i < 8U; ++i) {
    bytes[i] = (uint8_t)(value >> (8U * i));
  }
}

int64_t encode_readI64Le(const uint8_t *bytes) {
  uint64_t value = encode_readU64Le(bytes);
  if (value <= INT64_MAX)
    return (int64_t)value;
  else
    return (int64_t)(-1 - (int64_t)(UINT64_MAX - value));
}

void encode_writeI64Le(uint8_t *bytes, int64_t value) {
  encode_writeU64Le(bytes, (uint64_t)value);
}

float encode_readF32Be(const uint8_t *bytes) {
  uint32_t bits = encode_readU32Be(bytes);
  float value;
  memcpy(&value, &bits, sizeof(value));
  return value;
}

void encode_writeF32Be(uint8_t *bytes, float value) {
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  encode_writeU32Be(bytes, bits);
}

float encode_readF32Le(const uint8_t *bytes) {
  uint32_t bits = encode_readU32Le(bytes);
  float value;
  memcpy(&value, &bits, sizeof(value));
  return value;
}

void encode_writeF32Le(uint8_t *bytes, float value) {
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  encode_writeU32Le(bytes, bits);
}
