#include "bsp/i2c.h"

#include "FreeRTOS.h"
#include "main.h"
#include "semphr.h"
#include "task.h"

#include "core/panic.h"

extern I2C_HandleTypeDef hi2c3;

/* 阻塞式 I2C3 主机（IST8310 磁力计）。整条总线由模块内静态互斥锁串行化，
 * 所有调用都必须给出有限超时；HAL 以 8 位地址左移后的形式传参。 */

#define I2C_ADDR_SHIFT 1U

static SemaphoreHandle_t i2cMutexHandle;
static StaticSemaphore_t i2cMutex_cb;
volatile i2c_stats_t i2c_stats[1];

void i2c_init(void) {
  i2cMutexHandle = xSemaphoreCreateMutexStatic(&i2cMutex_cb);
  if (!i2cMutexHandle)
    panic("i2c mutex creation failed");
}

static void recordError(unsigned index) {
  taskENTER_CRITICAL();
  i2c_stats[index].errors++;
  taskEXIT_CRITICAL();
}

static int lockAcquire(uint32_t timeout_ms) { return xSemaphoreTake(i2cMutexHandle, timeout_ms) == pdTRUE ? 0 : -1; }

static void lockRelease(void) {
  if (xSemaphoreGetMutexHolder(i2cMutexHandle) != xTaskGetCurrentTaskHandle() ||
      xSemaphoreGive(i2cMutexHandle) != pdTRUE)
    panic("Mutex release without ownership");
}

static int valid(uint8_t address7, const void *buffer, uint16_t length, uint32_t timeout_ms) {
  if (!buffer || !length)
    return -1;
  if (!timeout_ms || timeout_ms == portMAX_DELAY)
    return -1;
  if (address7 > 0x7FU) {
    return -1;
  } else {
    return 0;
  }
}

int i2c_read(uint8_t address7, uint8_t *rx, uint16_t length, uint32_t timeout_ms) {
  if (valid(address7, rx, length, timeout_ms))
    panic("I2C fatal error");
  if (lockAcquire(timeout_ms)) {
    recordError(0);
    return -1;
  }
  HAL_StatusTypeDef status =
      HAL_I2C_Master_Receive(&hi2c3, (uint16_t)(address7 << I2C_ADDR_SHIFT), rx, length, timeout_ms);
  lockRelease();
  if (status != HAL_OK) {
    recordError(0);
  }
  return status == HAL_OK ? 0 : -1;
}

int i2c_write(uint8_t address7, const uint8_t *data, uint16_t length, uint32_t timeout_ms) {
  if (valid(address7, data, length, timeout_ms))
    panic("I2C fatal error");
  if (lockAcquire(timeout_ms)) {
    recordError(0);
    return -1;
  }
  HAL_StatusTypeDef status =
      HAL_I2C_Master_Transmit(&hi2c3, (uint16_t)(address7 << I2C_ADDR_SHIFT), (uint8_t *)data, length, timeout_ms);
  lockRelease();
  if (status != HAL_OK) {
    recordError(0);
  }
  return status == HAL_OK ? 0 : -1;
}

int i2c_memRead(uint8_t address7, uint8_t reg, uint8_t *rx, uint16_t length, uint32_t timeout_ms) {
  if (valid(address7, rx, length, timeout_ms))
    panic("I2C fatal error");
  if (lockAcquire(timeout_ms)) {
    recordError(0);
    return -1;
  }
  HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c3, (uint16_t)(address7 << I2C_ADDR_SHIFT), reg, I2C_MEMADD_SIZE_8BIT,
                                              rx, length, timeout_ms);
  lockRelease();
  if (status != HAL_OK) {
    recordError(0);
  }
  return status == HAL_OK ? 0 : -1;
}

int i2c_memWrite(uint8_t address7, uint8_t reg, const uint8_t *data, uint16_t length, uint32_t timeout_ms) {
  if (valid(address7, data, length, timeout_ms))
    panic("I2C fatal error");
  if (lockAcquire(timeout_ms)) {
    recordError(0);
    return -1;
  }
  HAL_StatusTypeDef status = HAL_I2C_Mem_Write(&hi2c3, (uint16_t)(address7 << I2C_ADDR_SHIFT), reg,
                                               I2C_MEMADD_SIZE_8BIT, (uint8_t *)data, length, timeout_ms);
  lockRelease();
  if (status != HAL_OK) {
    recordError(0);
  }
  return status == HAL_OK ? 0 : -1;
}
