/**
 * @file bsp/usb.h
 * @brief USB FS CDC 收发（环形缓冲 + 静态 TX 缓冲，板级抽象）
 *
 * 接收由生成代码 CDC_Receive_FS 推入：挂接点 usb_onRx 为模块内部符号，
 * 不进本头文件，由 usbd_cdc_if.c 显式声明。
 */

#ifndef RMCB_USB_H_
#define RMCB_USB_H_

/**
 * @note 任务上下文，由调用方保证；契约违例调用 panic，可恢复错误计数并返回失败。
 */

#include <stddef.h>
#include <stdint.h>

/** 调试器可直读的统计（单一 USB 设备，取 [0]） */
typedef struct {
  uint32_t rx_dropped; /**< 接收缓冲满丢弃字节数（环形缓冲 dropped 的消费侧镜像） */
  uint32_t tx_dropped; /**< 有效数据提交失败放弃的字节数（未枚举 / 上次发送未完成 / 发送被拒） */
} usb_stats_t;

/** 读取与提交失败路径更新；调试器直接查看 */
extern volatile usb_stats_t usb_stats[1];

/**
 * @brief 读取主机发来的字节流
 * @param[out] buffer 输出缓冲。capacity 非零时必须非空。
 * @param[in] capacity 缓冲容量。为 0 时直接返回 0。
 * @return 实际读取的字节数（0 = 无数据）
 * @note 字节流不保证帧边界；仅一个消费者，多任务须串行化整个调用，组帧归上层。
 */
size_t usb_read(uint8_t *buffer, size_t capacity);

/**
 * @brief 发送数据到主机
 * @param[in] data 发送数据
 * @param[in] length 长度，1..512
 * @return 0 已提交发送；-1 未枚举、忙（上次发送未完成）或发送被拒
 * @note 复制到内部静态缓冲后提交，成功可复用原缓冲，但不保证主机收到。
 *       失败字节计入 tx_dropped，重试由调用方决定；所有 CDC 发送须经本接口。
 *       缓冲先预留、锁外复制，再于短临界区核对连接并提交；预留或在途时拒绝覆盖。
 */
int usb_write(const uint8_t *data, size_t length);

#endif /* RMCB_USB_H_ */
