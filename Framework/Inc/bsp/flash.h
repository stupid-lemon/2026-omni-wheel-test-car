/**
 * @file bsp/flash.h
 * @brief Sector 10/11 双扇区键值存储。
 *
 * @details
 * 读写在任务上下文以内部静态互斥锁串行化；字节编程、电压范围 1，硬件失败计入 flash_stats。
 */
#ifndef RMCB_FLASH_H_
#define RMCB_FLASH_H_

#include <stdint.h>

/** 单条记录的最大负载字节数。 */
#define FLASH_DATA_SIZE 56U
/** 可同时保存的不同 key 数量；超出属于预算违例。 */
#define FLASH_MAX_KEYS 32U

/** Flash 硬件操作错误统计。 */
typedef struct {
  uint32_t errors; /**< 解锁、擦写、校验或上锁失败次数。 */
} flash_stats_t;
/** 由互斥锁内的任务路径更新，供调试观察。 */
extern volatile flash_stats_t flash_stats[1];

/** 读取最新 CRC 有效记录。
 * @param[in] key 记录键，全部 uint16_t 值有效。
 * @param[out] data 接收缓冲，非空；失败保留输出。
 * @param[in] size 精确负载长度，1..FLASH_DATA_SIZE。
 * @return 0 成功；-1 键不存在或长度不匹配，正常未找到不计错。
 */
int flash_read(uint16_t key, void *data, uint8_t size);

/** 追加或更新记录，相同内容不重复写；满时复制各键最新值并切换扇区。
 * 仅初始化阶段保存，调用方须确保输出可容忍 Flash 停顿期间保持当前状态，不得并发操作其他 Flash。
 * 新扇区最后提交，旧扇区保留到下一次轮换；掉电可能丢失当前写入，不丢失已提交的旧值。
 * 非法参数、静态对象缺失、未初始化或 key 预算耗尽调用 panic。
 * @param[in] key 记录键。
 * @param[in] data 负载，非空，调用期间有效，不得指向保留 Flash 区。
 * @param[in] size 负载长度，1..FLASH_DATA_SIZE。
 * @return 0 已提交；-1 硬件操作失败，当前写入可能已生效，旧键仍可读取。
 */
int flash_write(uint16_t key, const void *data, uint8_t size);

#endif /* RMCB_FLASH_H_ */
