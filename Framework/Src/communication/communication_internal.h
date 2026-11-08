#ifndef RMCB_COMMUNICATION_INTERNAL_H_
#define RMCB_COMMUNICATION_INTERNAL_H_

#include "FreeRTOS.h"
#include "communication/communication.h"
#include "task.h"

/** @cond COMMUNICATION_INTERNAL */
/* SPSC 单写者索引通过 acquire/release 发布，字节和帧无需关中断或锁调度。 */
static inline uint32_t loadIndex(const uint32_t *index) { return __atomic_load_n(index, __ATOMIC_ACQUIRE); }
static inline void storeIndex(uint32_t *index, uint32_t value) { __atomic_store_n(index, value, __ATOMIC_RELEASE); }

static inline size_t loadCount(const size_t *count) { return __atomic_load_n(count, __ATOMIC_ACQUIRE); }
static inline void storeCount(size_t *count, size_t value) { __atomic_store_n(count, value, __ATOMIC_RELEASE); }

/* 诊断计数逐字段原子更新，不要求整组同一时刻。 */
static inline void countStat(uint32_t *counter) { (void)__atomic_fetch_add(counter, 1U, __ATOMIC_RELAXED); }

/* Rx 线程同步分发；消息载荷在返回前有效。 */
void communication_deliver(communication_t *link, const communication_message_t *message);

/* 所有协议共用的原始收发、缓冲与 UART 帧编解码。 */
void communication_canCreate(communication_t *link);
void communication_canReceive(communication_t *link);
int communication_canSend(communication_t *link, uint16_t command, const void *data, size_t length);
void communication_uartCreate(communication_t *link, uint8_t sof);
void communication_uartReceive(communication_t *link);
int communication_uartSend(communication_t *link, uint16_t command, const void *data, size_t length);

/** @endcond */

#endif
