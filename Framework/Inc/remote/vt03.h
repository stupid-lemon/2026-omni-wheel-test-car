/**
 * @file remote/vt03.h
 * @brief VT03 A9 遥控输入。
 * @details UART 使用 921600、8 数据位、无校验、1 停止位；接线和串口配置由调用方负责。
 * 访问上下文同 remote_init。合法 A9 帧刷新 100 ms 在线时间，全局结构保存最近完整 A9 数据。
 * 确认 A9 53 帧头后等待完整 21 字节，不按载荷中的帧头提前截断。
 * CRC 错误时从下一字节重新搜索，接收间隔达到 100 ms 时丢弃残帧。
 */
#ifndef RMCB_REMOTE_VT03_H_
#define RMCB_REMOTE_VT03_H_

#include "remote/remote.h"
#include <stddef.h>

/** VT03 协议虚表，将其地址传给 remote_init；串口使用 921600 8N1。 */
extern const remote_protocol_t remote_vt03_protocol;

/** 键盘位从低到高为 W/S/A/D/Shift/Ctrl/Q/E/R/F/G/Z/X/C/V/B。 */
typedef struct {
  int16_t mouseX;     /**< 协议报告的有符号移动量。 */
  int16_t mouseY;     /**< 协议报告的有符号移动量。 */
  int16_t mouseZ;     /**< 协议报告的有符号移动量。 */
  uint8_t mouseLeft;  /**< 保留 A9 两位原值。 */
  uint8_t mouseRight; /**< 保留 A9 两位原值。 */
  uint16_t keyboard;  /**< 按键位图，置位表示按下。 */
} remote_vt03_keyboard_t;

/** A9 53 固定 21 字节帧；按钮和模式保留协议原值，不映射业务开关。 */
typedef struct {
  float channel[4];             /**< 中位 1024、半行程 660，限幅到 [-1, 1]。 */
  uint16_t wheel;               /**< 11 位原始值。 */
  uint8_t mode;                 /**< 两位模式值。 */
  bool pause;                   /**< 暂停键，置位表示按下。 */
  bool fn1;                     /**< 自定义键 1，置位表示按下。 */
  bool fn2;                     /**< 自定义键 2，置位表示按下。 */
  bool trigger;                 /**< 扳机键，置位表示按下。 */
  uint8_t mouseMiddle;          /**< 两位原始值。 */
  remote_vt03_keyboard_t input; /**< 本 A9 帧内的鼠标键盘数据。 */
} remote_vt03_t;

/** VT03 组件维护的全局数据，业务只读；访问约束同 remote_init。 */
extern volatile remote_vt03_t remote_vt03;

#endif
