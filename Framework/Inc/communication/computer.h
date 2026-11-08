/**
 * @file communication/computer.h
 * @brief 上位机消息协议。
 * @details 使用 UART A0 帧；载荷通过公共 Rx/Tx 登记解释。
 * 沿用工程帧格式，不定义额外上位机命令或载荷结构。访问契约见 communication.h。
 */
#ifndef RMCB_COMMUNICATION_COMPUTER_H_
#define RMCB_COMMUNICATION_COMPUTER_H_

#include "communication/communication.h"

/** 上位机协议虚表；使用 config.uart，SOF 固定为 0xA0。 */
extern const communication_protocol_t communication_computer_protocol;

#endif
