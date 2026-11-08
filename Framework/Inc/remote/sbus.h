/**
 * @file remote/sbus.h
 * @brief SBUS 遥控共享数据接口。
 */

#ifndef RMCB_REMOTE_SBUS_H_
#define RMCB_REMOTE_SBUS_H_

#include "remote/remote.h"

/** SBUS 协议虚表，将其地址传给 remote_init。 */
extern const remote_protocol_t remote_sbus_protocol;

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

/** 普通 SBUS 通道按 172–1811 归一化为 [-1, 1]，中点为 992，越界截断。 */
typedef struct {
  float channel[16]; /**< 16 个模拟通道，归一化到 [-1, 1]。 */
  bool channel17;    /**< 数字通道 17。 */
  bool channel18;    /**< 数字通道 18。 */
} remote_sbus_t;

/** SBUS 组件维护的全局数据，业务只读；访问约束同 remote_init。 */
extern volatile remote_sbus_t remote_sbus;

#endif /* RMCB_REMOTE_SBUS_H_ */
