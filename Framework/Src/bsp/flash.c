#include "bsp/flash.h"

#include "FreeRTOS.h"
#include "main.h"
#include "semphr.h"
#include "task.h"
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "core/panic.h"

/*
 * 64 B 槽保存键、长度、CRC16、最多 56 B 负载及最后写入的提交字节；最多 32 键，分配见硬件资源文档。
 * 半写槽不重用，同值不写 Flash。首槽保存代数/提交标记；满时擦除另一扇区、复制最新值及本次更新，最后提交。
 * 旧扇区保留到下次轮换，掉电恢复选择最新有效代数；仍需保证电源完整性并实板验证。
 */

#define SECTOR_BYTES (128U * 1024U)
#define SLOT_BYTES 64U
#define SLOT_COUNT (SECTOR_BYTES / SLOT_BYTES)
#define RECORD_MAGIC 0x42U
#define BANK_MAGIC 0x4BU
#define COMMITTED 0U
#define ERASED 0xFFU
#define NO_BANK 2U

/** 固定槽；CRC 覆盖完整负载，committed 最后写入。 */
typedef struct {
  uint8_t magic;                 /**< 记录或扇区头标识。 */
  uint8_t committed;             /**< 0 表示提交完成。 */
  uint16_t crc;                  /**< 负载 CRC16-CCITT。 */
  uint16_t key;                  /**< 记录键；扇区头中为代数低半字。 */
  uint16_t size;                 /**< 记录长度；扇区头中为代数高半字。 */
  uint8_t data[FLASH_DATA_SIZE]; /**< 数据及擦除态填充。 */
} flash_slot_t;

/** 已提交键的内存索引。 */
typedef struct {
  uint16_t key;  /**< 键。 */
  uint16_t slot; /**< 当前扇区中的槽索引。 */
} flash_index_t;

static SemaphoreHandle_t flashMutexHandle;
static StaticSemaphore_t flashMutex_cb;
volatile flash_stats_t flash_stats[1];
static const uint32_t bases[2] = {0x080C0000UL, 0x080E0000UL};
static flash_index_t indexTable[FLASH_MAX_KEYS];
static uint32_t activeBank = NO_BANK, nextSlot, keyCount, generation;
static bool initialized;

static const flash_slot_t *slotAddress(uint32_t bank, uint32_t slot) {
  return (const flash_slot_t *)(uintptr_t)(bases[bank] + slot * SLOT_BYTES);
}

static uint16_t crc16(const void *data, size_t size) {
  const uint8_t *bytes = data;
  uint16_t crc = 0xFFFFU;
  for (size_t i = 0; i < size; ++i) {
    crc ^= (uint16_t)bytes[i] << 8U;
    for (unsigned bit = 0; bit < 8U; ++bit) {
      crc = (uint16_t)((crc << 1U) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
    }
  }
  return crc;
}

static bool validSlot(const flash_slot_t *slot, uint8_t magic) {
  if (slot->magic != magic || slot->committed != COMMITTED)
    return false;
  if (slot->crc != crc16(&slot->key, SLOT_BYTES - offsetof(flash_slot_t, key))) {
    return false;
  } else {
    return magic == BANK_MAGIC || (slot->size > 0U && slot->size <= FLASH_DATA_SIZE);
  }
}

static uint32_t bankGeneration(uint32_t bank) {
  uint32_t value;
  memcpy(&value, &slotAddress(bank, 0U)->key, sizeof(value));
  return value;
}

static uint32_t findKey(uint16_t key) {
  for (uint32_t i = 0; i < keyCount; ++i) {
    if (indexTable[i].key == key)
      return i;
  }
  return keyCount;
}

static bool erasedSlot(const flash_slot_t *slot) {
  const uint8_t *bytes = (const uint8_t *)slot;
  for (unsigned i = 0; i < SLOT_BYTES; ++i) {
    if (bytes[i] != ERASED)
      return false;
  }
  return true;
}

static void scanBank(void) {
  keyCount = 0U;
  nextSlot = 1U;
  for (uint32_t slot = 1U; slot < SLOT_COUNT; ++slot) {
    const flash_slot_t *record = slotAddress(activeBank, slot);
    /* 任意字节已写入即占用，禁止重用掉电留下的半写槽。 */
    if (!erasedSlot(record)) {
      nextSlot = slot + 1U;
    }
    if (!validSlot(record, RECORD_MAGIC))
      continue;
    uint32_t index = findKey(record->key);
    if (index == FLASH_MAX_KEYS)
      panic("Flash key budget exhausted");
    if (index == keyCount) {
      ++keyCount;
    }
    indexTable[index] = (flash_index_t){record->key, (uint16_t)slot};
  }
}

/* 创建模块互斥锁并扫描 Flash 元数据；不擦写 Flash。 */
void flash_init(void) {
  if (initialized)
    panic("Flash already initialized");
  flashMutexHandle = xSemaphoreCreateMutexStatic(&flashMutex_cb);
  if (!flashMutexHandle)
    panic("Flash mutex creation failed");
  bool a = validSlot(slotAddress(0U, 0U), BANK_MAGIC);
  bool b = validSlot(slotAddress(1U, 0U), BANK_MAGIC);
  if (a && b) {
    uint32_t delta = bankGeneration(1U) - bankGeneration(0U);
    activeBank = delta != 0U && delta < 0x80000000U ? 1U : 0U;
  } else if (a || b) {
    activeBank = a ? 0U : 1U;
  }
  if (activeBank != NO_BANK) {
    generation = bankGeneration(activeBank);
    scanBank();
  }
  initialized = true;
}

static void acquire(void) {
  if (!initialized)
    panic("Flash unavailable");
  if (xSemaphoreTake(flashMutexHandle, portMAX_DELAY) != pdTRUE)
    panic("Flash lock failed");
}

static void release(void) {
  if (xSemaphoreGetMutexHolder(flashMutexHandle) != xTaskGetCurrentTaskHandle() ||
      xSemaphoreGive(flashMutexHandle) != pdTRUE)
    panic("Mutex release without ownership");
}

static void validate(const void *data, uint8_t size) {
  if (!data || !size || size > FLASH_DATA_SIZE)
    panic("Flash invalid payload");
}

static int eraseBank(uint32_t bank) {
  FLASH_EraseInitTypeDef erase = {.TypeErase = FLASH_TYPEERASE_SECTORS,
                                  .Sector = bank == 0U ? FLASH_SECTOR_10 : FLASH_SECTOR_11,
                                  .NbSectors = 1U,
                                  .VoltageRange = FLASH_VOLTAGE_RANGE_1};
  uint32_t error;
  return HAL_FLASHEx_Erase(&erase, &error) == HAL_OK ? 0 : -1;
}

static int programSlot(uint32_t bank, uint32_t slot, flash_slot_t *record) {
  record->crc = crc16(&record->key, SLOT_BYTES - offsetof(flash_slot_t, key));
  const uint8_t *bytes = (const uint8_t *)record;
  uint32_t address = bases[bank] + slot * SLOT_BYTES;
  for (unsigned i = 0; i < SLOT_BYTES; ++i) {
    if (i == offsetof(flash_slot_t, committed) || bytes[i] == ERASED)
      continue;
    HAL_StatusTypeDef status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_BYTE, address + i, bytes[i]);
    FLASH_FlushCaches();
    if (status != HAL_OK)
      return -1;
  }
  if (memcmp((const void *)(uintptr_t)address, record, SLOT_BYTES))
    return -1;
  HAL_StatusTypeDef status =
      HAL_FLASH_Program(FLASH_TYPEPROGRAM_BYTE, address + offsetof(flash_slot_t, committed), COMMITTED);
  FLASH_FlushCaches();
  if (status != HAL_OK) {
    return -1;
  } else {
    return validSlot(slotAddress(bank, slot), record->magic) ? 0 : -1;
  }
}

static flash_slot_t makeRecord(uint16_t key, const void *data, uint8_t size) {
  flash_slot_t record;
  memset(&record, ERASED, sizeof(record));
  record.magic = RECORD_MAGIC;
  record.key = key;
  record.size = size;
  memcpy(record.data, data, size);
  return record;
}

static int switchBank(flash_slot_t *pending, uint32_t index) {
  uint32_t target = activeBank == 0U ? 1U : 0U;
  if (eraseBank(target) != 0)
    return -1;
  uint32_t slot = 1U;
  for (uint32_t i = 0; i < keyCount; ++i) {
    if (i == index)
      continue;
    flash_slot_t copy = *slotAddress(activeBank, indexTable[i].slot);
    if (!validSlot(&copy, RECORD_MAGIC))
      panic("Flash index damaged");
    copy.committed = ERASED;
    if (programSlot(target, slot++, &copy) != 0)
      return -1;
  }
  if (programSlot(target, slot++, pending) != 0)
    return -1;
  /* 最后提交扇区头，作为切换完成的标记。 */
  flash_slot_t header;
  memset(&header, ERASED, sizeof(header));
  header.magic = BANK_MAGIC;
  uint32_t nextGeneration = generation + 1U;
  memcpy(&header.key, &nextGeneration, sizeof(nextGeneration));
  int result = programSlot(target, 0U, &header);
  /* HAL 失败时检查提交字，按实际可恢复状态切换活动扇区。 */
  if (validSlot(slotAddress(target, 0U), BANK_MAGIC)) {
    activeBank = target;
    generation = nextGeneration;
    scanBank();
  }
  return result;
}

int flash_read(uint16_t key, void *data, uint8_t size) {
  validate(data, size);
  acquire();
  uint32_t index = findKey(key);
  int result = -1;
  if (index < keyCount) {
    const flash_slot_t *record = slotAddress(activeBank, indexTable[index].slot);
    if (!validSlot(record, RECORD_MAGIC))
      panic("Flash index damaged");
    if (record->size == size) {
      memcpy(data, record->data, size);
      result = 0;
    }
  }
  release();
  return result;
}

int flash_write(uint16_t key, const void *data, uint8_t size) {
  validate(data, size);
  uintptr_t source = (uintptr_t)data;
  if (source < bases[1] + SECTOR_BYTES && source + size > bases[0])
    panic("Flash source overlaps storage");
  acquire();
  uint32_t index = findKey(key);
  if (index == FLASH_MAX_KEYS)
    panic("Flash key budget exhausted");
  if (index < keyCount) {
    const flash_slot_t *latest = slotAddress(activeBank, indexTable[index].slot);
    if (!validSlot(latest, RECORD_MAGIC))
      panic("Flash index damaged");
    if (latest->size == size && memcmp(latest->data, data, size) == 0) {
      release();
      return 0;
    }
  }
  /* 追加记录，空间不足时先复制有效记录并切换扇区。 */
  flash_slot_t pending = makeRecord(key, data, size);
  int result = -1;
  if (HAL_FLASH_Unlock() == HAL_OK) {
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR |
                           FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
    if (activeBank == NO_BANK || nextSlot >= SLOT_COUNT) {
      result = switchBank(&pending, index);
    } else {
      uint32_t slot = nextSlot++;
      result = programSlot(activeBank, slot, &pending);
      if (validSlot(slotAddress(activeBank, slot), RECORD_MAGIC)) {
        if (index == keyCount) {
          ++keyCount;
        }
        indexTable[index] = (flash_index_t){key, (uint16_t)slot};
      }
    }
  }
  if (HAL_FLASH_Lock() != HAL_OK) {
    result = -1;
  }
  if (result != 0) {
    ++flash_stats[0].errors;
  }
  release();
  return result;
}
