/**
 * @file bsp/uart.h
 * @brief UART 字节流订阅与异步发送。
 */

#ifndef RMCB_UART_H_
#define RMCB_UART_H_

/**
 * @note 任务上下文，由调用方保证；契约违例调用 panic，可恢复错误计数并返回失败。
 */

#include <stddef.h>
#include <stdint.h>

/** 单次发送上限（字节） */
#define UART_TX_MAX 512U

/** UART 端口（C 板外壳丝印名；丝印与 STM32 实例不对应，见用户手册第 11 页警示） */
typedef enum {
  UART_1,    /**< 丝印 UART1（3pin）：STM32 USART6（PG14/PG9），裁判系统 */
  UART_2,    /**< 丝印 UART2（4pin）：STM32 USART1（PA9/PB7），通用串口 */
  UART_DBUS, /**< 丝印 DBUS：STM32 USART3，100000 波特 / 9 位字长 / 偶校验 / 仅收，遥控器接收机 */
  UART_COUNT,
} uart_t;

/**
 * @brief 订阅回调函数原型
 * @note 在 High 优先级 UART Rx 任务上下文执行，见 subscribe。
 */
typedef void (*uart_callback_t)(uart_t port, const uint8_t *data, uint16_t length, uint32_t receivedAtMs,
                                void *context);

/** 调试器可直读的统计（volatile 全局单例） */
typedef struct {
  uint32_t received;        /**< 已分发的接收字节数 */
  uint32_t transmitted;     /**< 已提交硬件的发送字节数，不代表对端确认 */
  uint32_t dropped;         /**< 软件接收环或批次描述符满丢弃的字节数；不含 DMA 被覆盖的数据 */
  uint32_t tx_dropped;      /**< 丢弃提交次数：无缓冲、队列满或硬件启动失败 */
  uint32_t errors;          /**< HAL 错误回调与发送启动失败次数 */
  uint32_t rx_arm_failures; /**< 接收 DMA 启动失败次数（通信任务自动重试） */
} uart_stats_t;

/** 通信任务与中断路径更新；调试器直接查看 */
extern volatile uart_stats_t uart_stats[UART_COUNT];

/**
 * @brief 订阅端口接收数据（整批分发，非逐字节）
 * @param[in] port UART 端口
 * @param[in] callback 回调，必须非空
 * @param[in] context 回调上下文，原样透传
 * @note 每端口独占，无注销；重复注册保留原订阅并 panic，非法参数 panic。
 *       Rx 任务每轮每端口最多交付 128 字节，轮末延时 1 ms，调度延迟另计。
 *       回调不阻塞/延时且可能先于注册返回；data 仅回调期间有效，context 覆盖订阅期。
 *       上层负责组帧/重同步。receivedAtMs 为所属 DMA 中断的 uint32_t RTOS
 * 毫秒，拆分保留原时间，不混合批次，非逐字节到达或采样时间。 每端口软件环 512 B（可用 511 B）、描述符 32
 * 项，任一满即丢弃计数；可随时注册，注册时丢弃软件/DMA 旧数据。 256 B DMA
 * 环由半满/满/空闲中断搬运，延迟覆盖无法精确计数或保证完整性。 DMA
 * 错误由任务中止残留接收再重挂，不中止发送；接收中止失败不可恢复。
 */
void uart_subscribe(uart_t port, uart_callback_t callback, void *context);

/** 串口的 8 位有效数据格式。 */
typedef enum {
  UART_FRAME_8N1,
  UART_FRAME_8E2,
} uart_frame_format_t;

/**
 * 将专用端口配置为只接收，并按 UART 空闲间隔交付固定长度帧。
 * 正常帧须连续发送且以空闲间隔结束。callback 在 UART Rx 任务中执行，数据仅本次调用有效。
 * 端口须无其他订阅或发送。帧长为 1..32 字节，调用方负责协议校验。
 */
void uart_subscribeFrame(uart_t port, uint32_t baudRate, uart_frame_format_t format, uint16_t frameLength,
                         uart_callback_t callback, void *context);

/**
 * @brief 发送数据（复制入队，非阻塞）
 * @param[in] port UART 端口
 * @param[in] data 发送数据
 * @param[in] length 长度，1..UART_TX_MAX；DBUS 和专用帧接收端口禁止提交发送
 * @return 0 已复制入队，可立即复用原缓冲。-1 表示发送缓冲或队列无空位。
 * @note 入队不等于已发送；每路 4 队列项，由 BelowNormal Tx 任务串行启动中断发送。
 *       提交和发送完成通知 Tx，最多每 1 ms 重查，调度延迟另计。
 */
int uart_write(uart_t port, const uint8_t *data, uint16_t length);

#endif /* RMCB_UART_H_ */
