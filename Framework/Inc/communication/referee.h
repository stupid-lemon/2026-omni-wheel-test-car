/**
 * @file communication/referee.h
 * @brief 裁判系统消息协议。
 * @details 使用 UART A5 帧；消息类型和命令见 referee_types.h。
 * 长度范围、接收存储和周期发送通过公共 Rx/Tx 登记，不另设服务接口。
 * 交互载荷由调用方构造，字段语义、发送频率及业务有效期由调用方保证。
 */
#ifndef RMCB_COMMUNICATION_REFEREE_H_
#define RMCB_COMMUNICATION_REFEREE_H_

#include "communication/communication.h"
#include "communication/referee_types.h"

/** 裁判协议虚表；使用 config.uart，SOF 固定为 0xA5。 */
extern const communication_protocol_t communication_referee_protocol;

#endif
