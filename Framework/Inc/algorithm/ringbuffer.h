/**
 * @file algorithm/ringbuffer.h
 * @brief 调用方静态存储的 SPSC 字节环形缓冲。
 *
 * 对象和数据区覆盖整个使用期，创建后不得复制、移动或直接修改字段；dropped 可只读访问。
 * 数据区长度至少为 2 且为 2 的幂，可用容量为长度减一。
 * 对象、数据区及读写区域不得相互重叠；数据区仅由本模块访问。
 *
 * 单生产者调用 write，单消费者串行调用 read、peek 和 clear。
 * 多生产者或多消费者须在外层串行化。
 * 除 create 外均为 ISR-safe，调用方保证上述并发约束。
 * volatile 不提供通用内存屏障；固件依赖单核 Cortex-M4 与当前编译器的数据复制、索引发布顺序。
 * 移植或更改优化配置时须重新验证。
 */
#ifndef RMCB_RINGBUFFER_H_
#define RMCB_RINGBUFFER_H_

#include <stddef.h>
#include <stdint.h>

/** 调用方持有的完整存储类型；零初始化不等于已创建。 */
typedef struct {
  uint8_t *data;             /**< 绑定的数据区，创建后不变。 */
  size_t size;               /**< 数据区长度，字节；创建后不变。 */
  volatile size_t head;      /**< 写位置，仅生产者修改。 */
  volatile size_t tail;      /**< 读位置，仅消费者修改。 */
  volatile uint32_t dropped; /**< 因满丢弃的字节数，仅生产者累加，按 uint32_t 回绕。 */
} ringbuffer_t;

/** 绑定存储并清除未读数据和丢弃计数；不分配内存，不擦除数据区内容。
 * @param[out] buffer 缓冲对象。
 * @param[in] storage 调用方静态数据区。
 * @param[in] size 数据区长度，至少为 2 且为 2 的幂。
 * @note 非法参数调用 panic。
 * @note 创建或重新创建时不得有任何并发访问。
 */
void ringbuffer_create(ringbuffer_t *buffer, uint8_t *storage, size_t size);

/** 写入可容纳的前缀，其余计入 dropped，不阻塞、不覆盖未读数据。
 * @param[in,out] buffer 已创建的缓冲。
 * @param[in] src 源数据。
 * @param[in] length 请求字节数。
 * @return 实际写入字节数；零长度返回 0，不改变缓冲；NULL 参数调用 panic。
 */
size_t ringbuffer_write(ringbuffer_t *buffer, const uint8_t *src, size_t length);

/** 复制并消费未读数据。
 * @param[in,out] buffer 已创建的缓冲。
 * @param[out] dst 目标区域。
 * @param[in] capacity 目标容量，字节。
 * @return 实际读出字节数；空缓冲或零容量返回 0，保留缓冲和输出；NULL 参数调用 panic。
 */
size_t ringbuffer_read(ringbuffer_t *buffer, uint8_t *dst, size_t capacity);

/** 复制未读数据，不消费；须与该实例的其他消费者操作串行。
 * @param[in] buffer 已创建的缓冲。
 * @param[out] dst 目标区域。
 * @param[in] capacity 目标容量，字节。
 * @return 实际复制字节数；空缓冲或零容量返回 0，保留输出；NULL 参数调用 panic。
 */
size_t ringbuffer_peek(const ringbuffer_t *buffer, uint8_t *dst, size_t capacity);

/** 丢弃调用中采样到的未读数据，只推进消费位置，不改变 dropped，可与生产者并发。
 * @param[in,out] buffer 已创建的缓冲。
 * @return 实际丢弃字节数；NULL 调用 panic。采样后发布的新数据保留。
 */
size_t ringbuffer_clear(ringbuffer_t *buffer);

#endif /* RMCB_RINGBUFFER_H_ */
