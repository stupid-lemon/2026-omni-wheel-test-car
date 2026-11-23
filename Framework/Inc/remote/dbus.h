/**
 * @file remote/dbus.h
 * @brief DBUS 遥控接收接口。
 */

#ifndef RMCB_REMOTE_DBUS_H_
#define RMCB_REMOTE_DBUS_H_

#include "remote/input.h"
#include "bsp/uart.h"
#include "core/watchdog.h"

/* 接收机模拟通道归一化使用的协议行程。 */
/** 协议模拟通道下端值。 */
#define REMOTE_DBUS_CHANNEL_MIN 364U
/** 协议模拟通道中心值。 */
#define REMOTE_DBUS_CHANNEL_CENTER 1024
/** 协议模拟通道上端值。 */
#define REMOTE_DBUS_CHANNEL_MAX 1684U
/** 中心到端点的归一化行程。 */
#define REMOTE_DBUS_CHANNEL_HALF_RANGE 660.0f

#define REMOTE_DBUS_FRAME_LENGTH 18U

/** 接收实例。调用方分配并零初始化，解码字段和 online 供业务只读，其余字段由组件管理。 */
typedef struct {
  float channel[4];                                              /**< 四个模拟通道，归一化到 [-1, 1]。 */
  remote_triswitch_t triswitchL;  /**< 左侧三档开关位置。 */
  remote_triswitch_t triswitchR; /**< 右侧三档开关位置。 */
  int16_t mouseX;                                                /**< 鼠标 X 轴有符号移动量。 */
  int16_t mouseY;                                                /**< 鼠标 Y 轴有符号移动量。 */
  int16_t mouseZ;                                                /**< 鼠标 Z 轴有符号移动量。 */
  remote_switch_t mouseLeft;                                                /**< 鼠标左键是否按下。 */
  remote_switch_t mouseRight;                                               /**< 鼠标右键是否按下。 */
  remote_keyboard_t keyboard;
  float wheel;                                                   /**< 拨轮数据为 0 时按中位处理 */
  watchdog_t *online; /**< 创建后通过 online->status 读取实时在线状态。 */

  uint8_t frame[REMOTE_DBUS_FRAME_LENGTH];
} remote_dbus_t;

/**
 * 独占订阅指定 UART。实例须零初始化，只能绑定一次，订阅期间须保持地址和存储有效。
 * DBUS 无帧头，首个通过字段检查的帧即发布。字段检查不保证恢复错位或损坏数据。
 * BSP 按协议配置专用 UART RX 和 DMA，仅交付空闲间隔分隔的定长帧，协议回调负责校验。
 * 在线超时为 100 ms，按 UART 接收中断时间计算。
 * 创建后由同一业务任务串行更新、查询状态和读取数据，禁止 ISR 访问。
 * 业务循环先调用 update，再检查 online->status 并读取解码字段。
 * 协议无 CRC 保证，在线状态不能单独承担执行器安全策略。
 * @param[in,out] receiver 调用方持有的接收实例。
 * @param[in] port 由调用方配置的串口。
 */
void remote_dbus_create(remote_dbus_t *receiver, uart_t port);

/** 在线时在调度锁内直接解码接收缓冲。须在创建后周期调用。 */
void remote_dbus_update(remote_dbus_t *receiver);

#endif /* RMCB_REMOTE_DBUS_H_ */
