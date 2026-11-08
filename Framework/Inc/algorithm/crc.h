/**
 * @file algorithm/crc.h
 * @brief RoboMaster CRC8/CRC16 计算。
 * @details CRC8 多项式 0x31，CRC16 多项式 0x1021，均为输入输出反射、无最终异或。
 * 无可变全局状态。并发调用时，调用方保证输入不被修改。
 */
#ifndef RMCB_CRC_H_
#define RMCB_CRC_H_
#include <stddef.h>
#include <stdint.h>

/** RoboMaster CRC8 初值。 */
#define CRC8_INIT UINT8_C(0xFF)
/** RoboMaster CRC16 初值。 */
#define CRC16_INIT UINT16_C(0xFFFF)

/** @param data 可读输入；仅 length 为零时允许 NULL。
 * @param length 输入字节数，不含 CRC 存储空间。
 * @param seed 首段使用 CRC8_INIT，后续段传入上一段结果。
 * @return CRC8；零长度返回 seed。
 */
uint8_t crc_crc8(const void *data, size_t length, uint8_t seed);
/** @param data 可读输入；仅 length 为零时允许 NULL。
 * @param length 输入字节数，不含 CRC 存储空间。
 * @param seed 首段使用 CRC16_INIT，后续段传入上一段结果。
 * @return CRC16；零长度返回 seed。
 */
uint16_t crc_crc16(const void *data, size_t length, uint16_t seed);

#endif
