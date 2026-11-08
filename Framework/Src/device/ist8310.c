#include "device/ist8310.h"

#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "core/panic.h"
#include "bsp/gpio.h"
#include "bsp/i2c.h"

/* iSentek IST8310：单次测量模式。 */
#define IST8310_ADDRESS 0x0EU
#define IST8310_TIMEOUT_MS 10U
#define IST8310_READY_ATTEMPTS 5U

/** 初始化寄存器及其配置值。 */
typedef struct {
  uint8_t reg;   /**< 寄存器地址。 */
  uint8_t value; /**< 待写入的寄存器值。 */
} register_value_t;

static const register_value_t config[] = {
    {0x0B, 0x0C}, /* CNTL2: DREN=1, DRP=1 (active high), SRST=0 */
    {0x41, 0x09}, /* AVGCNTL: 2x averaging, same as reference */
    {0x42, 0xC0}, /* PDCNTL: set/reset pulse duration */
};
static bool initialized;

static void delayMs(uint32_t delay_ms) { vTaskDelay(delay_ms + 1U); }

static int readRegisters(uint8_t reg, uint8_t *data, uint16_t length) {
  return i2c_memRead(IST8310_ADDRESS, reg, data, length, IST8310_TIMEOUT_MS);
}

static int writeRegister(uint8_t reg, uint8_t value) {
  return i2c_memWrite(IST8310_ADDRESS, reg, &value, 1, IST8310_TIMEOUT_MS);
}

/* 任务上下文串行初始化，含约 100 ms 复位等待；失败停机。
 * 单次测量、DRDY 高有效；无并发读取时可重新初始化，不注册回调或执行校准。 */
void ist8310_init(void) {
  initialized = false;
  gpio_write(GPIO_IST8310_RSTN, false);
  delayMs(50);
  gpio_write(GPIO_IST8310_RSTN, true);
  delayMs(50);

  uint8_t value;
  if (readRegisters(0x00, &value, 1) != 0 || value != 0x10U)
    panic("IST8310 chip id mismatch");
  for (size_t i = 0; i < sizeof(config) / sizeof(config[0]); ++i) {
    if (writeRegister(config[i].reg, config[i].value) != 0)
      panic("IST8310 config write failed");
    delayMs(1);
    if (readRegisters(config[i].reg, &value, 1) != 0 || value != config[i].value)
      panic("IST8310 config readback failed");
  }
  /* 硬件复位后应处于待机；不把自清除的单次触发位当作静态配置回读。 */
  if (readRegisters(0x0A, &value, 1) != 0 || (value & 0x0FU) != 0)
    panic("IST8310 not idle");
  initialized = true;
}

static int32_t decodeSigned16(const uint8_t *data) {
  uint32_t value = (uint32_t)data[0] | ((uint32_t)data[1] << 8);
  return value >= 0x8000U ? (int32_t)value - 65536 : (int32_t)value;
}

int ist8310_read(ist8310_sample_t *sample) {
  if (!sample || !initialized)
    panic("IST8310 invalid read");
  if (writeRegister(0x0A, 0x01) != 0)
    return -1;
  delayMs(6);
  for (unsigned attempt = 0; attempt < IST8310_READY_ATTEMPTS; ++attempt) {
    uint8_t status;
    if (readRegisters(0x02, &status, 1) != 0)
      return -1;
    if (status & 0x01U) {
      uint8_t data[6];
      /* 读完数据会清除 DRDY / DOR；即使覆盖也消费数据，允许下一次调用恢复。 */
      if (readRegisters(0x03, data, sizeof(data)) != 0)
        return -1;
      if (status & 0x02U)
        return -1;
      ist8310_sample_t result;
      for (unsigned axis = 0; axis < 3; ++axis) {
        result.mag[axis] = (float)decodeSigned16(&data[axis * 2U]) * 0.3f;
      }
      *sample = result;
      return 0;
    }
    if (attempt + 1U < IST8310_READY_ATTEMPTS) {
      delayMs(1);
    }
  }
  return -1;
}
