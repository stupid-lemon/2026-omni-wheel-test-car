#include "bsp/spi.h"

#include "FreeRTOS.h"
#include "main.h"
#include "semphr.h"
#include "task.h"
#include <stdbool.h>
#include <string.h>

#include "core/panic.h"

extern SPI_HandleTypeDef hspi1;

/* BMI088 两路 CS 独立、低有效。事务/超时契约见 spi.h。
 * HAL_SPI_TransmitReceive_DMA 按普通 SRAM 暂存容量分块；暂存仅持锁时使用，无并发访问。
 * tx 缺省填 0xFF，rx 缺省丢弃输入。 */

#define SPI_SCRATCH_SIZE 32U
#define SPI_TRANSFER_ERROR 1U
#define SPI_TRANSFER_TIMEOUT 2U

/** SPI 设备片选的硬件映射。 */
typedef struct {
  GPIO_TypeDef *port; /**< GPIO 端口。 */
  uint16_t pin;       /**< 片选 GPIO 引脚掩码。 */
} cs_desc_t;

static const cs_desc_t chipSelects[SPI_COUNT] = {
    {SPI1_CS_ACCEL_GPIO_Port, SPI1_CS_ACCEL_Pin},
    {SPI1_CS_GYRO_GPIO_Port, SPI1_CS_GYRO_Pin},
};

static SemaphoreHandle_t spiMutexHandle;
static StaticSemaphore_t spiMutex_cb;
static SemaphoreHandle_t dmaDoneHandle;
static StaticSemaphore_t dmaDone_cb;
static volatile bool dmaActive;
static volatile int dmaResult;
static uint8_t scratchTx[SPI_SCRATCH_SIZE];
static uint8_t scratchRx[SPI_SCRATCH_SIZE];

volatile spi_stats_t spi_stats[SPI_COUNT];

static void completeDma(SPI_HandleTypeDef *spi, int result) {
  if (spi != &hspi1 || !dmaActive)
    return;
  dmaResult = result;
  /* 先发布完成状态，再直接唤醒持有 SPI 互斥锁的任务。 */
  BaseType_t wake = pdFALSE;
  (void)xSemaphoreGiveFromISR(dmaDoneHandle, &wake);
  portYIELD_FROM_ISR(wake);
}

void spi_init(void) {
  spiMutexHandle = xSemaphoreCreateMutexStatic(&spiMutex_cb);
  dmaDoneHandle = xSemaphoreCreateBinaryStatic(&dmaDone_cb);
  if (!spiMutexHandle || !dmaDoneHandle)
    panic("SPI RTOS objects creation failed");
  /* 片选空闲高必须逐脚按各自端口写：加计 CS 在 GPIOA、陀螺 CS 在 GPIOB，
   * 不能把两脚的引脚掩码合成一个 WritePin（会把掩码落到第一个端口上）。
   */
  for (size_t i = 0; i < SPI_COUNT; ++i) {
    HAL_GPIO_WritePin(chipSelects[i].port, chipSelects[i].pin, GPIO_PIN_SET);
  }
}

static void recordFailure(spi_t device, unsigned failure) {
  taskENTER_CRITICAL();
  if (failure & SPI_TRANSFER_TIMEOUT) {
    spi_stats[device].timeouts++;
  }
  if (failure & SPI_TRANSFER_ERROR) {
    spi_stats[device].errors++;
  }
  taskEXIT_CRITICAL();
}

/* 返回错误/超时位，允许完成错误恰逢超时时同时记录两类诊断。 */
static unsigned transferChunk(spi_t device, const spi_segment_t *segment, size_t offset, size_t length,
                              uint32_t startedAt_ms, uint32_t timeout_ms) {
  if (HAL_GetTick() - startedAt_ms >= timeout_ms) {
    recordFailure(device, SPI_TRANSFER_TIMEOUT);
    return SPI_TRANSFER_TIMEOUT;
  }

  /* DMA 暂存必须位于普通 SRAM；调用方缓冲可以位于 CCMRAM。 */
  if (segment->tx) {
    memcpy(scratchTx, segment->tx + offset, length);
  } else {
    memset(scratchTx, 0xFF, length);
  }
  (void)xSemaphoreTake(dmaDoneHandle, 0U);
  dmaResult = 0;
  dmaActive = true;
  unsigned failure =
      HAL_SPI_TransmitReceive_DMA(&hspi1, scratchTx, scratchRx, (uint16_t)length) == HAL_OK ? 0U : SPI_TRANSFER_ERROR;
  if (!failure) {
    while (dmaResult == 0) {
      uint32_t elapsed_ms = HAL_GetTick() - startedAt_ms;
      if (elapsed_ms >= timeout_ms) {
        failure = SPI_TRANSFER_TIMEOUT;
        break;
      }
      (void)xSemaphoreTake(dmaDoneHandle, timeout_ms - elapsed_ms);
    }
    if (dmaResult < 0) {
      failure |= SPI_TRANSFER_ERROR;
    }
  }
  dmaActive = false;
  if (failure) {
    recordFailure(device, failure);
    if (HAL_SPI_Abort(&hspi1) != HAL_OK)
      panic("SPI abort failed");
  }

  /* 完成或同步中止后才清理令牌、复用暂存。 */
  (void)xSemaphoreTake(dmaDoneHandle, 0U);
  if (!failure && segment->rx) {
    memcpy(segment->rx + offset, scratchRx, length);
  }
  return failure;
}

int spi_transact(spi_t device, const spi_segment_t *segments, size_t count, uint32_t timeout_ms) {
  if ((unsigned)device >= SPI_COUNT || !segments || !count)
    panic("SPI fatal error");
  if (!timeout_ms || timeout_ms == portMAX_DELAY)
    panic("SPI fatal error");
  for (size_t i = 0; i < count; ++i) {
    if (!segments[i].length)
      panic("SPI fatal error");
  }

  if (xSemaphoreTake(spiMutexHandle, timeout_ms) != pdTRUE) {
    recordFailure(device, SPI_TRANSFER_TIMEOUT);
    return -1;
  }

  /* 一次事务内保持选中设备，逐段使用 DMA 暂存区。 */
  const cs_desc_t *cs = &chipSelects[device];
  for (size_t i = 0; i < SPI_COUNT; ++i) {
    HAL_GPIO_WritePin(chipSelects[i].port, chipSelects[i].pin, GPIO_PIN_SET);
  }
  HAL_GPIO_WritePin(cs->port, cs->pin, GPIO_PIN_RESET);

  uint32_t startedAt_ms = HAL_GetTick();
  unsigned failure = 0U;
  for (size_t i = 0; i < count && !failure; ++i) {
    const spi_segment_t *segment = &segments[i];
    size_t offset = 0;
    while (offset < segment->length) {
      size_t chunk = segment->length - offset;
      if (chunk > SPI_SCRATCH_SIZE) {
        chunk = SPI_SCRATCH_SIZE;
      }
      failure = transferChunk(device, segment, offset, chunk, startedAt_ms, timeout_ms);
      if (failure)
        break;
      offset += chunk;
    }
  }

  /* 释放片选后更新结果并归还总线。 */
  HAL_GPIO_WritePin(cs->port, cs->pin, GPIO_PIN_SET);
  if (!failure) {
    spi_stats[device].transactions++;
  }
  if (xSemaphoreGetMutexHolder(spiMutexHandle) != xTaskGetCurrentTaskHandle() ||
      xSemaphoreGive(spiMutexHandle) != pdTRUE)
    panic("Mutex release without ownership");
  return failure ? -1 : 0;
}

int spi_transfer(spi_t device, const uint8_t *tx, uint8_t *rx, uint16_t length, uint32_t timeout_ms) {
  spi_segment_t segment = {tx, rx, length};
  return spi_transact(device, &segment, 1, timeout_ms);
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *spi) { completeDma(spi, 1); }
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *spi) { completeDma(spi, -1); }
