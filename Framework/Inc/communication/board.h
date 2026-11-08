/**
 * @file communication/board.h
 * @brief 板间消息协议。
 * @details 使用 CAN 标准帧，ID 直接作为消息命令。
 * 载荷使用公共 Rx/Tx 登记，不另设板间服务对象。访问契约见 communication.h。
 */
#ifndef RMCB_COMMUNICATION_BOARD_H_
#define RMCB_COMMUNICATION_BOARD_H_

#include "communication/communication.h"

/** 板间协议虚表；使用 config.can。 */
extern const communication_protocol_t communication_board_protocol;

#endif
