/**
 * @file remote/vt03.h
 * @brief VT03 A9 遥控输入。
 * @details UART 使用 921600、8 数据位、无校验、1 停止位；调用方提供匹配的接线。
 * 访问上下文同 remote_vt03_create。合法 A9 帧刷新 100 ms 在线时间，接收实例保存最近完整 A9 数据。
 * A9 53 帧固定为 21 字节，校验 CRC16 后交付。
 */
#ifndef RMCB_REMOTE_VT03_H_
#define RMCB_REMOTE_VT03_H_

#include "remote/input.h"
#include "bsp/uart.h"
#include "core/watchdog.h"
#include <stddef.h>

#define REMOTE_VT03_FRAME_LENGTH 21U

/** 接收实例。调用方分配并零初始化，解码字段和 online 供业务只读，其余字段由组件管理。 */
typedef struct {
  float channel[4];             /**< 中位 1024、半行程 660，限幅到 [-1, 1]。 */
  uint16_t wheel;               /**< 11 位原始值。 */
  uint8_t mode;                 /**< 两位模式值。 */
  remote_switch_t pause;                   /**< 暂停键，置位表示按下。 */
  remote_switch_t fn1;                     /**< 自定义键 1，置位表示按下。 */
  remote_switch_t fn2;                     /**< 自定义键 2，置位表示按下。 */
  remote_switch_t trigger;                 /**< 扳机键，置位表示按下。 */
  uint8_t mouseMiddle;          /**< 两位原始值。 */
  int16_t mouseX;     /**< 协议报告的有符号移动量。 */
  int16_t mouseY;     /**< 协议报告的有符号移动量。 */
  int16_t mouseZ;     /**< 协议报告的有符号移动量。 */
  uint8_t mouseLeft;  /**< 保留 A9 两位原值。 */
  uint8_t mouseRight; /**< 保留 A9 两位原值。 */
  remote_keyboard_t keyboard;
  watchdog_t *online; /**< 创建后通过 online->status 读取实时在线状态。 */

  uint8_t frame[REMOTE_VT03_FRAME_LENGTH];
} remote_vt03_t;

/**
 * 独占订阅指定 UART。实例须零初始化，只能绑定一次，订阅期间须保持地址和存储有效。
 * 串口参数和接线须匹配 VT03。
 * BSP 按协议配置专用 UART RX 和 DMA，仅交付空闲间隔分隔的定长帧，协议回调负责校验。
 * 在线超时为 100 ms，按 UART 接收中断时间计算。
 * 创建后由同一业务任务串行更新、查询状态和读取数据，禁止 ISR 访问。
 * 业务循环先调用 update，再检查 online->status 并读取解码字段。
 * @param[in,out] receiver 调用方持有的接收实例。
 * @param[in] port 由调用方配置的串口。
 */
void remote_vt03_create(remote_vt03_t *receiver, uart_t port);

/** 在线时在调度锁内直接解码接收缓冲。须在创建后周期调用。 */
void remote_vt03_update(remote_vt03_t *receiver);

#endif
