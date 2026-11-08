/**
 * @file bsp/adc.h
 * @brief ADC 同步采样（板级抽象）
 */

#ifndef RMCB_ADC_H_
#define RMCB_ADC_H_

/**
 * @note 任务上下文，由调用方保证；契约违例调用 panic，可恢复错误返回失败，不设统计。
 */

#include <stdint.h>

/** ADC 通道 */
typedef enum {
  ADC_EXT,  /**< ADC3_IN8（PF10，板载电池电压分压 ADC_BAT，非独立外部输入口） */
  ADC_TEMP, /**< ADC1 内部温度传感器 */
  ADC_VREF, /**< ADC1 内部基准 Vrefint */
  ADC_COUNT,
} adc_t;

/**
 * @brief 同步单次采样
 * @param[in] channel ADC 通道
 * @param[out] code 12 位原始码
 * @return 0 成功。-1 表示等锁、配置、启动或转换失败，保留 code。
 * @note Start / Poll / Stop 同步序列，内部互斥锁串行化，可多任务并发调用；
 *       参数非法、同步对象异常或转换后的停止操作失败时停机。
 *       原始码到物理量的换算由上层完成（TEMP / VREF 换算常数见参考手册）。
 */
int adc_read(adc_t channel, uint16_t *code);

#endif /* RMCB_ADC_H_ */
