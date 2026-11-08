#include "device/bmi088.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "bsp/gpio.h"
#include "bsp/spi.h"
#include "core/dwt.h"
#include "core/panic.h"

/* 协议与时序：BST-BMI088-DS000-19。 */
#define BMI088_SPI_TIMEOUT_MS 10U
#define BMI088_ACC_SCALE (9.80665f / 10920.0f)
#define BMI088_GYRO_SCALE (2000.0f * 0.017453292519943295f / 32768.0f)

/** 初始化寄存器及其配置值。 */
typedef struct {
  uint8_t reg;   /**< 寄存器地址。 */
  uint8_t value; /**< 待写入的寄存器值。 */
} register_value_t;

static const register_value_t accelConfig[] = {
    {0x7D, 0x04}, /* ACC_PWR_CTRL: enable */
    {0x7C, 0x00}, /* ACC_PWR_CONF: active */
    {0x40, 0xAB}, /* ACC_CONF: mandatory bit7, normal, 800 Hz */
    {0x41, 0x00}, /* ACC_RANGE: 3 g */
    {0x53, 0x0A}, /* INT1_IO_CTRL: output enabled, push-pull, active high */
    {0x58, 0x04}, /* INT_MAP_DATA: DRDY -> INT1 */
};
static const register_value_t gyroConfig[] = {
    {0x0F, 0x00}, /* GYRO_RANGE: 2000 deg/s */
    {0x10, 0x82}, /* GYRO_BANDWIDTH: bit7 read-only 1, 1000 Hz / 116 Hz */
    {0x11, 0x00}, /* GYRO_LPM1: normal */
    {0x15, 0x80}, /* GYRO_INT_CTRL: DRDY enabled */
    {0x16, 0x01}, /* INT3_INT4_IO_CONF: INT3 push-pull, active high */
    {0x18, 0x01}, /* INT3_INT4_IO_MAP: DRDY -> INT3 */
};

static bool initialized;

static SemaphoreHandle_t drdyHandle;
static StaticSemaphore_t drdy_cb;
static volatile bmi088_event_t accelEvent, gyroEvent;
static bool eventsInitialized;
static void onIrq(gpio_t source, bool high, void *context) {
  (void)high;
  (void)context;
  volatile bmi088_event_t *event = source == GPIO_ACCEL_INT ? &accelEvent : &gyroEvent;
  event->timeUs = dwt_getUsFromIsr();
  ++event->sequence;
  /* 二值信号量合并唤醒；最新序号和时间独立保留，不经过 timer 服务。 */
  BaseType_t wake = pdFALSE;
  (void)xSemaphoreGiveFromISR(drdyHandle, &wake);
  portYIELD_FROM_ISR(wake);
}
void bmi088_getEvents(bmi088_event_t *accel, bmi088_event_t *gyro) {
  if (!eventsInitialized || !accel || !gyro)
    panic("IMU invalid snapshot");
  /* 64 位时间与序号必须来自同一次 ISR 更新。 */
  taskENTER_CRITICAL();
  *accel = accelEvent;
  *gyro = gyroEvent;
  taskEXIT_CRITICAL();
}
int bmi088_wait(uint32_t timeout_ms) {
  if (!eventsInitialized || !timeout_ms || timeout_ms == portMAX_DELAY)
    panic("IMU invalid wait");
  return xSemaphoreTake(drdyHandle, timeout_ms) == pdTRUE ? 0 : -1;
}

/* 多等一个 tick，保证即使调用恰在 tick 边沿前也满足最小物理等待时间。 */
static void delayMs(uint32_t delay_ms) { vTaskDelay(delay_ms + 1U); }

/* 地址与数据同段发送；加计 tx={地址,dummy,6×0xFF}，数据取 rx[2..7]。 */
static int readRegisters(spi_t device, uint8_t reg, uint8_t *data, uint16_t length) {
  uint8_t tx[8];
  uint8_t rx[8];
  uint16_t offset = device == SPI_IMU_ACC ? 2U : 1U;
  memset(tx, 0xFF, sizeof(tx));
  tx[0] = reg | 0x80U;
  if (spi_transfer(device, tx, rx, (uint16_t)(length + offset), BMI088_SPI_TIMEOUT_MS) != 0)
    return -1;
  memcpy(data, &rx[offset], length);
  return 0;
}

static int writeRegister(spi_t device, uint8_t reg, uint8_t value) {
  const uint8_t tx[2] = {reg, value};
  if (spi_transfer(device, tx, NULL, sizeof(tx), BMI088_SPI_TIMEOUT_MS) != 0)
    return -1;
  else
    return 0;
}

static int checkId(spi_t device, uint8_t expected) {
  uint8_t id;
  if (readRegisters(device, 0x00, &id, 1) != 0)
    return -1;
  if (id != expected)
    return -1;
  else
    return 0;
}

static int configure(spi_t device, const register_value_t *config, size_t count) {
  for (size_t i = 0; i < count; ++i) {
    uint8_t value;
    if (writeRegister(device, config[i].reg, config[i].value) != 0)
      return -1;
    /* 包括加计上电 450us 与省电模式下的访问间隔，初始化阶段用任务延时。 */
    delayMs(device == SPI_IMU_GYRO && config[i].reg == 0x11 ? 30U : 2U);
    if (readRegisters(device, config[i].reg, &value, 1) != 0)
      return -1;
    if (value != config[i].value)
      return -1;
  }
  return 0;
}

/* 任务上下文串行初始化；独占 DRDY 订阅，配置高有效推挽输出。
 * 含阻塞等待，失败停机；无并发读取时可重新初始化，不执行校准或温控。 */
void bmi088_init(void) {
  if (!eventsInitialized) {
    drdyHandle = xSemaphoreCreateBinaryStatic(&drdy_cb);
    if (!drdyHandle)
      panic("IMU semaphore creation failed");
    eventsInitialized = true;
    gpio_registerIrq(GPIO_ACCEL_INT, onIrq, NULL);
    gpio_registerIrq(GPIO_GYRO_INT, onIrq, NULL);
  }
  /* 唤醒、复位并回读配置后才开放读取。 */
  uint8_t ignored;
  initialized = false;
  delayMs(80);
  /* 首次加计读仅用于产生 CS 上升沿，切换到 SPI 模式。 */
  if (readRegisters(SPI_IMU_ACC, 0x00, &ignored, 1) != 0)
    panic("BMI088 accel wake failed");
  delayMs(2);
  if (checkId(SPI_IMU_ACC, 0x1E) != 0 || checkId(SPI_IMU_GYRO, 0x0F) != 0)
    panic("BMI088 chip id mismatch");
  if (writeRegister(SPI_IMU_ACC, 0x7E, 0xB6) != 0 || writeRegister(SPI_IMU_GYRO, 0x14, 0xB6) != 0)
    panic("BMI088 reset failed");
  delayMs(80);
  if (readRegisters(SPI_IMU_ACC, 0x00, &ignored, 1) != 0)
    panic("BMI088 accel wake after reset failed");
  delayMs(2);
  if (checkId(SPI_IMU_ACC, 0x1E) != 0 || checkId(SPI_IMU_GYRO, 0x0F) != 0)
    panic("BMI088 chip id mismatch after reset");
  if (configure(SPI_IMU_ACC, accelConfig, sizeof(accelConfig) / sizeof(accelConfig[0])) != 0 ||
      configure(SPI_IMU_GYRO, gyroConfig, sizeof(gyroConfig) / sizeof(gyroConfig[0])) != 0)
    panic("BMI088 configuration failed");
  delayMs(80);
  initialized = true;
}

static int32_t decodeSigned16(const uint8_t *data) {
  uint32_t value = (uint32_t)data[0] | ((uint32_t)data[1] << 8);
  return value >= 0x8000U ? (int32_t)value - 65536 : (int32_t)value;
}

static int readVector(spi_t device, uint8_t reg, float scale, float out[3]) {
  uint8_t bytes[6];
  if (readRegisters(device, reg, bytes, sizeof(bytes)) != 0)
    return -1;
  float result[3];
  for (unsigned i = 0; i < 3; ++i) {
    result[i] = (float)decodeSigned16(&bytes[2U * i]) * scale;
  }
  memcpy(out, result, sizeof(result));
  return 0;
}
static int readTemperature(float *out) {
  uint8_t bytes[2];
  if (readRegisters(SPI_IMU_ACC, 0x22, bytes, sizeof(bytes)) != 0)
    return -1;
  int32_t raw = ((int32_t)bytes[0] << 3) | (bytes[1] >> 5);
  if (raw >= 1024) {
    raw -= 2048;
  }
  *out = (float)raw * 0.125f + 23.0f;
  return 0;
}
int bmi088_readAccel(float out[3]) {
  if (!out || !initialized)
    panic("BMI088 invalid read");
  return readVector(SPI_IMU_ACC, 0x12, BMI088_ACC_SCALE, out);
}
int bmi088_readGyro(float out[3]) {
  if (!out || !initialized)
    panic("BMI088 invalid read");
  return readVector(SPI_IMU_GYRO, 0x02, BMI088_GYRO_SCALE, out);
}
int bmi088_readTemperature(float *out) {
  if (!out || !initialized)
    panic("BMI088 invalid temperature read");
  return readTemperature(out);
}
int bmi088_read(bmi088_sample_t *sample) {
  if (!sample || !initialized)
    panic("BMI088 invalid read");
  bmi088_sample_t result;
  if (readVector(SPI_IMU_ACC, 0x12, BMI088_ACC_SCALE, result.accel))
    return -1;
  if (readVector(SPI_IMU_GYRO, 0x02, BMI088_GYRO_SCALE, result.gyro))
    return -1;
  if (readTemperature(&result.temperature))
    return -1;
  *sample = result;
  return 0;
}
