/**
 * @file algorithm/encode.h
 * @brief 大小端字节序与定宽数值编解码。
 */
#ifndef RMCB_ENCODE_H_
#define RMCB_ENCODE_H_

#include <stdint.h>

/**
 * 字节缓冲可未对齐，调用方保证至少有对应类型宽度的可读/可写字节。
 * Be 表示高字节在前，Le 表示低字节在前；有符号整数在线路上使用补码。
 * F32 按 IEEE 754 binary32 原始位编码，运行平台须使用该 float 表示。
 * 不检查长度、不分配内存、不访问共享状态；空缓冲属于契约违例并调用 panic。
 * 任意字节序列均可解码；浮点 NaN/Inf 不作有效性检查，不做物理量定标。
 */

/** 读取大端 uint16_t，缓冲至少 2 字节。
 * @param[in] bytes 非空输入缓冲，至少 2 字节。
 * @return 按指定字节序解码的数值。
 */
uint16_t encode_readU16Be(const uint8_t *bytes);
/** 写入大端 uint16_t，缓冲至少 2 字节。
 * @param[out] bytes 非空输出缓冲，至少 2 字节。
 * @param[in] value 待编码的数值。
 */
void encode_writeU16Be(uint8_t *bytes, uint16_t value);
/** 读取大端 int16_t，缓冲至少 2 字节。
 * @param[in] bytes 非空输入缓冲，至少 2 字节。
 * @return 按指定字节序解码的数值。
 */
int16_t encode_readI16Be(const uint8_t *bytes);
/** 写入大端 int16_t，缓冲至少 2 字节。
 * @param[out] bytes 非空输出缓冲，至少 2 字节。
 * @param[in] value 待编码的数值。
 */
void encode_writeI16Be(uint8_t *bytes, int16_t value);
/** 读取小端 uint16_t，缓冲至少 2 字节。
 * @param[in] bytes 非空输入缓冲，至少 2 字节。
 * @return 按指定字节序解码的数值。
 */
uint16_t encode_readU16Le(const uint8_t *bytes);
/** 写入小端 uint16_t，缓冲至少 2 字节。
 * @param[out] bytes 非空输出缓冲，至少 2 字节。
 * @param[in] value 待编码的数值。
 */
void encode_writeU16Le(uint8_t *bytes, uint16_t value);
/** 读取小端 int16_t，缓冲至少 2 字节。
 * @param[in] bytes 非空输入缓冲，至少 2 字节。
 * @return 按指定字节序解码的数值。
 */
int16_t encode_readI16Le(const uint8_t *bytes);
/** 写入小端 int16_t，缓冲至少 2 字节。
 * @param[out] bytes 非空输出缓冲，至少 2 字节。
 * @param[in] value 待编码的数值。
 */
void encode_writeI16Le(uint8_t *bytes, int16_t value);
/** 读取大端 uint32_t，缓冲至少 4 字节。
 * @param[in] bytes 非空输入缓冲，至少 4 字节。
 * @return 按指定字节序解码的数值。
 */
uint32_t encode_readU32Be(const uint8_t *bytes);
/** 写入大端 uint32_t，缓冲至少 4 字节。
 * @param[out] bytes 非空输出缓冲，至少 4 字节。
 * @param[in] value 待编码的数值。
 */
void encode_writeU32Be(uint8_t *bytes, uint32_t value);
/** 读取大端 int32_t，缓冲至少 4 字节。
 * @param[in] bytes 非空输入缓冲，至少 4 字节。
 * @return 按指定字节序解码的数值。
 */
int32_t encode_readI32Be(const uint8_t *bytes);
/** 写入大端 int32_t，缓冲至少 4 字节。
 * @param[out] bytes 非空输出缓冲，至少 4 字节。
 * @param[in] value 待编码的数值。
 */
void encode_writeI32Be(uint8_t *bytes, int32_t value);
/** 读取小端 uint32_t，缓冲至少 4 字节。
 * @param[in] bytes 非空输入缓冲，至少 4 字节。
 * @return 按指定字节序解码的数值。
 */
uint32_t encode_readU32Le(const uint8_t *bytes);
/** 写入小端 uint32_t，缓冲至少 4 字节。
 * @param[out] bytes 非空输出缓冲，至少 4 字节。
 * @param[in] value 待编码的数值。
 */
void encode_writeU32Le(uint8_t *bytes, uint32_t value);
/** 读取小端 int32_t，缓冲至少 4 字节。
 * @param[in] bytes 非空输入缓冲，至少 4 字节。
 * @return 按指定字节序解码的数值。
 */
int32_t encode_readI32Le(const uint8_t *bytes);
/** 写入小端 int32_t，缓冲至少 4 字节。
 * @param[out] bytes 非空输出缓冲，至少 4 字节。
 * @param[in] value 待编码的数值。
 */
void encode_writeI32Le(uint8_t *bytes, int32_t value);
/** 读取大端 uint64_t，缓冲至少 8 字节。
 * @param[in] bytes 非空输入缓冲，至少 8 字节。
 * @return 按指定字节序解码的数值。
 */
uint64_t encode_readU64Be(const uint8_t *bytes);
/** 写入大端 uint64_t，缓冲至少 8 字节。
 * @param[out] bytes 非空输出缓冲，至少 8 字节。
 * @param[in] value 待编码的数值。
 */
void encode_writeU64Be(uint8_t *bytes, uint64_t value);
/** 读取大端 int64_t，缓冲至少 8 字节。
 * @param[in] bytes 非空输入缓冲，至少 8 字节。
 * @return 按指定字节序解码的数值。
 */
int64_t encode_readI64Be(const uint8_t *bytes);
/** 写入大端 int64_t，缓冲至少 8 字节。
 * @param[out] bytes 非空输出缓冲，至少 8 字节。
 * @param[in] value 待编码的数值。
 */
void encode_writeI64Be(uint8_t *bytes, int64_t value);
/** 读取小端 uint64_t，缓冲至少 8 字节。
 * @param[in] bytes 非空输入缓冲，至少 8 字节。
 * @return 按指定字节序解码的数值。
 */
uint64_t encode_readU64Le(const uint8_t *bytes);
/** 写入小端 uint64_t，缓冲至少 8 字节。
 * @param[out] bytes 非空输出缓冲，至少 8 字节。
 * @param[in] value 待编码的数值。
 */
void encode_writeU64Le(uint8_t *bytes, uint64_t value);
/** 读取小端 int64_t，缓冲至少 8 字节。
 * @param[in] bytes 非空输入缓冲，至少 8 字节。
 * @return 按指定字节序解码的数值。
 */
int64_t encode_readI64Le(const uint8_t *bytes);
/** 写入小端 int64_t，缓冲至少 8 字节。
 * @param[out] bytes 非空输出缓冲，至少 8 字节。
 * @param[in] value 待编码的数值。
 */
void encode_writeI64Le(uint8_t *bytes, int64_t value);
/** 读取大端 IEEE 754 binary32，缓冲至少 4 字节。
 * @param[in] bytes 非空输入缓冲，至少 4 字节。
 * @return 按指定字节序解码的数值。
 */
float encode_readF32Be(const uint8_t *bytes);
/** 写入大端 IEEE 754 binary32，缓冲至少 4 字节。
 * @param[out] bytes 非空输出缓冲，至少 4 字节。
 * @param[in] value 待编码的数值。
 */
void encode_writeF32Be(uint8_t *bytes, float value);
/** 读取小端 IEEE 754 binary32，缓冲至少 4 字节。
 * @param[in] bytes 非空输入缓冲，至少 4 字节。
 * @return 按指定字节序解码的数值。
 */
float encode_readF32Le(const uint8_t *bytes);
/** 写入小端 IEEE 754 binary32，缓冲至少 4 字节。
 * @param[out] bytes 非空输出缓冲，至少 4 字节。
 * @param[in] value 待编码的数值。
 */
void encode_writeF32Le(uint8_t *bytes, float value);

#endif /* RMCB_ENCODE_H_ */
