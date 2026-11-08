#include "bsp/adc.h"

#include "FreeRTOS.h"
#include "main.h"
#include "semphr.h"
#include "task.h"
#include <stdbool.h>

#include "core/panic.h"

extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc3;

/* 温度/Vrefint 要求采样 ≥10 us；PCLK2/4=21 MHz、480 cycles≈22.9 us，外部通道同配置。
 * HAL_ADC_ConfigChannel 自动置 ADC1 内部通道 TSVREFE。 */

#define ADC_SAMPLETIME ADC_SAMPLETIME_480CYCLES
#define ADC_CONVERSION_TIMEOUT_MS 10U

/** ADC 逻辑通道的硬件映射。 */
typedef struct {
  ADC_HandleTypeDef *handle; /**< HAL ADC 句柄。 */
  uint32_t channel;          /**< HAL ADC 通道编号。 */
} adc_channel_t;

static const adc_channel_t channels[ADC_COUNT] = {
    {&hadc3, ADC_CHANNEL_8},
    {&hadc1, ADC_CHANNEL_TEMPSENSOR},
    {&hadc1, ADC_CHANNEL_VREFINT},
};

static SemaphoreHandle_t adcMutexHandle;
static StaticSemaphore_t adcMutex_cb;

void adc_init(void) {
  adcMutexHandle = xSemaphoreCreateMutexStatic(&adcMutex_cb);
  if (!adcMutexHandle)
    panic("adc mutex creation failed");
}

int adc_read(adc_t channel, uint16_t *code) {
  if ((unsigned)channel >= ADC_COUNT || !code)
    panic("ADC fatal error");
  if (xSemaphoreTake(adcMutexHandle, ADC_CONVERSION_TIMEOUT_MS) != pdTRUE)
    return -1;

  const adc_channel_t *entry = &channels[channel];
  ADC_ChannelConfTypeDef config = {0};
  config.Channel = entry->channel;
  config.Rank = 1;
  config.SamplingTime = ADC_SAMPLETIME;

  /* 转换成功后才更新输出，并在已启动时停止 ADC。 */
  int result = -1;
  bool stopFailed = false;
  if (HAL_ADC_ConfigChannel(entry->handle, &config) == HAL_OK && HAL_ADC_Start(entry->handle) == HAL_OK) {
    if (HAL_ADC_PollForConversion(entry->handle, ADC_CONVERSION_TIMEOUT_MS) == HAL_OK) {
      *code = (uint16_t)HAL_ADC_GetValue(entry->handle);
      result = 0;
    }
    stopFailed = HAL_ADC_Stop(entry->handle) != HAL_OK;
  }

  if (xSemaphoreGetMutexHolder(adcMutexHandle) != xTaskGetCurrentTaskHandle() ||
      xSemaphoreGive(adcMutexHandle) != pdTRUE)
    panic("Mutex release without ownership");
  if (stopFailed)
    panic("ADC fatal error");
  return result;
}
