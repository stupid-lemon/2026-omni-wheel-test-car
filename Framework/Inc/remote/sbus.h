/**
 * @file remote/sbus.h
 * @brief SBUS 遥控接收接口。
 */

#ifndef RMCB_REMOTE_SBUS_H_
#define RMCB_REMOTE_SBUS_H_

#include "remote/input.h"
#include "bsp/uart.h"
#include "core/watchdog.h"

/* 接收机模拟通道归一化使用的协议行程。 */
/** 协议模拟通道下端值。 */
#define REMOTE_SBUS_CHANNEL_MIN 172U
/** 协议模拟通道中心值。 */
#define REMOTE_SBUS_CHANNEL_CENTER 992
/** 协议模拟通道上端值。 */
#define REMOTE_SBUS_CHANNEL_MAX 1811U
/** 中心到下端的归一化行程。 */
#define REMOTE_SBUS_CHANNEL_LOW_RANGE 820.0f
/** 中心到上端的归一化行程。 */
#define REMOTE_SBUS_CHANNEL_HIGH_RANGE 819.0f

#define REMOTE_SBUS_FRAME_LENGTH 25U

/** 接收实例。调用方分配并零初始化，通道字段保存最近完整帧，与 online 均供业务只读，其余字段由组件管理。 */
typedef struct {
  float channel[16]; /**< 16 个模拟通道，归一化到 [-1, 1]。 */
  remote_switch_t channel17;    /**< 数字通道 17。 */
  remote_switch_t channel18;    /**< 数字通道 18。 */
  watchdog_t *online; /**< 创建后通过 online->status 读取实时在线状态。 */

  uint8_t frame[REMOTE_SBUS_FRAME_LENGTH];
} remote_sbus_t;

/**
 * 独占订阅指定 UART。实例须零初始化，只能绑定一次，订阅期间须保持地址和存储有效。
 * SBUS 使用 100000、8 数据位、偶校验、2 停止位；调用方负责匹配接收机信号极性。
 * BSP 按协议配置专用 UART RX 和 DMA，仅交付空闲间隔分隔的定长帧，协议回调负责校验。
 * 在线超时为 100 ms，按 UART 接收中断时间计算。
 * 创建后由同一业务任务串行更新、查询状态和读取数据，禁止 ISR 访问。
 * 业务循环先调用 update，再检查 online->status 并读取通道。
 * 协议无 CRC 保证，在线状态不能单独承担执行器安全策略。
 * @param[in,out] receiver 调用方持有的接收实例。
 * @param[in] port 由调用方配置的串口。
 */
void remote_sbus_create(remote_sbus_t *receiver, uart_t port);

/** 在线时在调度锁内直接解码接收缓冲。须在创建后周期调用。 */
void remote_sbus_update(remote_sbus_t *receiver);

#endif /* RMCB_REMOTE_SBUS_H_ */
