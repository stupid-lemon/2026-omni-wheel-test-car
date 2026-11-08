/**
 * @file remote/remote.h
 * @brief 遥控协议选择与在线状态接口。
 *
 * @details
 * 超时阈值为 100 ms，按完成帧所属批次的 UART DMA 搬运中断时间计算。
 * 过期批次不解码并清残帧，批次间隔达到超时阈值时重新组帧；队满丢弃整批并使解析连续性失效。
 * 时间为 uint32_t RTOS 毫秒数，相邻批次及查询间隔须小于完整回绕周期。
 * DBUS 和 SBUS 均不提供 CRC 保证，在线状态不能单独承担执行器安全策略。
 * 初始化前由调用方配置串口格式和接线，板载 DBUS 反相电路不能直接视为 SBUS 配置。
 * 无重复初始化、协议切换、停止或反初始化；强制删除内部任务不构成反初始化。
 */

#ifndef RMCB_REMOTE_H_
#define RMCB_REMOTE_H_

#include "bsp/uart.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** 遥控接收与在线状态。 */
typedef enum {
  REMOTE_STATUS_WAITING,    /**< 尚未收到合法帧。 */
  REMOTE_STATUS_ONLINE,     /**< 有新近合法帧且未报告失控或丢帧。 */
  REMOTE_STATUS_FRAME_LOST, /**< 接收机报告丢帧。 */
  REMOTE_STATUS_FAILSAFE,   /**< 接收机报告失控保护。 */
  REMOTE_STATUS_TIMEOUT,    /**< 合法帧已超时。 */
} remote_status_t;

/** 公共组帧缓冲，只由活动协议访问。 */
typedef struct {
  uint8_t data[25]; /**< 当前最长的 SBUS 帧为 25 字节。 */
  size_t length;    /**< 活动协议已积累的字节数。 */
} remote_buffer_t;

/** 协议虚表，其地址用于选择和识别协议实现，生命周期覆盖接收期。
 * 全局只绑定一个组件，reset、receive 串行执行，不得查询、重入或阻塞组件。
 * receive 在 remote 任务中于调度锁外处理一个字节，组帧、校验和解码均在锁外完成。
 * 完整帧解码后，协议在同一短时调度锁内写入自己的全局数据并调用 remote_markReceived。
 */
typedef struct remote_protocol {
  void (*reset)(void); /**< 可选，复位协议特有的解析状态；公共缓冲已清空。 */
  /** 未完成有效帧时保留协议全局数据及在线记录。 */
  void (*receive)(remote_buffer_t *buffer, uint8_t byte);
} remote_protocol_t;

/** 协议扩展接口，仅由活动协议的 receive 在写入全局数据的同一调度锁内调用。
 * 更新公共在线状态和完成帧所属批次的 UART ISR 时间；不获取时间、不自行加锁，不供业务调用。
 * @param[in] status 完整有效帧报告的 ONLINE、FRAME_LOST 或 FAILSAFE 状态。
 */
void remote_markReceived(remote_status_t status);

/** 仅供调试观察。初始化后由 remote 线程更新，查询接口不修改。
 * 与查询结果可能来自不同时刻，不构成一致快照，不替代查询接口。 */
extern volatile remote_status_t remote_status;

/** 绑定协议虚表和串口，创建 BelowNormal 优先级任务；非法参数、重复初始化或初始化失败调用 debug_panic。
 * 查询及协议全局数据读取须由同一高于 BelowNormal 的业务任务串行执行，禁止 ISR 访问。
 * 业务只读当前协议的全局数据，读取前检查 remote_isOnline，读取期间不得延时或阻塞。
 * 启动丢弃旧缓存，积压不刷新接收时效；中断时间非逐字节到达或采样时间，DMA 覆盖/中断延迟限制同 UART。
 * DBUS 无帧头，字段检查不保证恢复错位或损坏数据。返回不代表在线，端口独占订阅遵守 UART 契约。
 * @param[in] protocol 非 NULL 的静态协议虚表，地址同时标识所选协议，生命周期覆盖接收期。
 * @param[in] port 独占订阅的串口，硬件通信参数须与协议匹配。
 */
void remote_init(const remote_protocol_t *protocol, uart_t port);

/** 查询在线状态，不修改调试状态；未初始化调用 debug_panic，上下文同 remote_init。
 * @return 有新近合法且未报告丢帧或失控的数据返回 true，否则返回 false。
 */
bool remote_isOnline(void);

#endif /* RMCB_REMOTE_H_ */
