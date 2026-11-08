#include "bsp/can.h"

#include "FreeRTOS.h"
#include "main.h"
#include "queue.h"
#include "task.h"
#include <stdbool.h>

#include "core/panic.h"

extern CAN_HandleTypeDef hcan1, hcan2;

/* F407 两路 bxCAN 共用 28 组过滤器，已分配 bank 见 can.h；每次配置 SlaveStartFilterBank=8。
 * ISR 只搬运到共享 Rx 队列；Rx 分发订阅，Tx 独占启动、过滤器、bus-off 恢复和发送。 */

#define CAN_SUBSCRIPTION_COUNT 8U
#define CAN_RETRY_INTERVAL_MS 100U
#define CAN_RECOVERY_TIMEOUT_MS 100U
#define CAN_RX_BATCH 8U
#define CAN_CLIENT_BANK 8U
#define CAN_RX_QUEUE_DEPTH 32U
#define CAN_TX_QUEUE_DEPTH 16U
#define CAN_TASK_STACK_WORDS 512U

/** CAN 接收订阅与回调上下文。 */
typedef struct {
  uint32_t id;       /**< 匹配标识符及帧格式标志。 */
  uint32_t mask;     /**< 标识符匹配掩码。 */
  can_callback_t fn; /**< 任务接收回调。 */
  void *context;     /**< 调用方提供的回调上下文。 */
} subscription_t;

/** CAN 接收队列中的总线与帧快照。 */
typedef struct {
  can_t bus;              /**< 接收总线。 */
  can_frame_t frame;      /**< 接收到的数据帧副本。 */
  uint32_t receivedAt_ms; /**< ISR 搬运时的 RTOS 毫秒数。 */
} can_rx_event_t;

/** @cond CAN_INTERNAL */
typedef struct {
  can_frame_t frame;
  uint32_t expiresAt_ms;
  bool pending;
} latest_t;

typedef struct {
  uint16_t feedbackId;
  uint16_t commandId;
  uint16_t commandMask;
  const void *owner;
} endpoint_t;
/** 单路 CAN 的运行状态。 */
typedef struct {
  CAN_HandleTypeDef *handle;                            /**< HAL CAN 句柄。 */
  uint8_t bankBase;                                     /**< 本总线过滤器组起始索引。 */
  subscription_t subscriptions[CAN_SUBSCRIPTION_COUNT]; /**< 有界接收订阅表。 */
  uint8_t count;                                        /**< 已使用的订阅项数。 */
  bool running;                                         /**< 总线是否已成功启动。 */
  bool startAttempted;                                  /**< 是否已尝试启动。 */
  bool filtersDirty;                                    /**< 过滤器配置是否需要重新应用。 */
  uint32_t lastStart_ms;                                /**< 最近启动尝试的毫秒时刻。 */
  QueueHandle_t txQueue;
  StaticQueue_t txQueue_cb;
  uint8_t txQueue_buffer[CAN_TX_QUEUE_DEPTH * sizeof(can_frame_t)];
  latest_t latest[8];      /**< 独占 ID 的最新帧槽。 */
  uint8_t latestCount;     /**< 已预留槽数。 */
  uint8_t latestCursor;    /**< 下一次扫描位置。 */
  endpoint_t endpoints[8]; /**< 已声明的标准 CAN 设备端点。 */
  uint8_t endpointCount;   /**< 端点占用数。 */
} can_bus_t;
/** @endcond */

static QueueHandle_t rxQueue;
static StaticQueue_t rxQueue_cb;
static uint8_t rxQueue_buffer[CAN_RX_QUEUE_DEPTH * sizeof(can_rx_event_t)];

static can_bus_t buses[CAN_COUNT] = {
    {.handle = &hcan1, .bankBase = 0U},
    {.handle = &hcan2, .bankBase = CAN_CLIENT_BANK},
};

volatile can_stats_t can_stats[CAN_COUNT];

static TaskHandle_t txWorker;

static void receiveTask(void *argument);
static void transmitTask(void *argument);

void can_init(void) {
  rxQueue = xQueueCreateStatic(CAN_RX_QUEUE_DEPTH, sizeof(can_rx_event_t), rxQueue_buffer, &rxQueue_cb);
  if (!rxQueue)
    panic("CAN Rx queue creation failed");
  for (unsigned i = 0; i < CAN_COUNT; ++i) {
    buses[i].txQueue =
        xQueueCreateStatic(CAN_TX_QUEUE_DEPTH, sizeof(can_frame_t), buses[i].txQueue_buffer, &buses[i].txQueue_cb);
    if (!buses[i].txQueue)
      panic("CAN Tx queue creation failed");
  }
  /* 两个线程及队列就绪后才允许 Tx 启用总线通知。 */
  vTaskSuspendAll();
  if (xTaskCreate(receiveTask, "canRx", CAN_TASK_STACK_WORDS, NULL, 40, NULL) != pdPASS ||
      xTaskCreate(transmitTask, "canTx", CAN_TASK_STACK_WORDS, NULL, 33, &txWorker) != pdPASS)
    panic("CAN task creation failed");
  (void)xTaskResumeAll();
}

/* 订阅的 id/mask 决定 bank 的 32 位过滤器内容：
 * 32 位寄存器 = STID[10:0] << 21 | EXID[17:0] << 3 | IDE << 2 | RTR << 1。
 * 帧类型由 id 唯一决定，故 IDE 恒被锁定；RTR 恒为 1，只收数据帧。 */
static void packFilter(const subscription_t *sub, CAN_FilterTypeDef *filter) {
  const bool extended = (sub->id & CAN_EFF_FLAG) != 0U;
  const uint32_t id = sub->id & (extended ? CAN_EFF_MASK : CAN_SFF_MASK);
  const uint32_t mask = sub->mask & (extended ? CAN_EFF_MASK : CAN_SFF_MASK);

  uint32_t id_register;
  uint32_t mask_register;
  if (extended) {
    id_register = (((id >> 18) & 0x7FFU) << 21) | ((id & 0x3FFFFU) << 3) | (1U << 2);
    mask_register = (((mask >> 18) & 0x7FFU) << 21) | ((mask & 0x3FFFFU) << 3);
  } else {
    id_register = (id & 0x7FFU) << 21;
    mask_register = (mask & 0x7FFU) << 21;
  }
  /* 只收数据帧，并锁定帧类型。 */
  mask_register |= (1U << 1) | (1U << 2);

  filter->FilterIdHigh = (uint16_t)(id_register >> 16);
  filter->FilterIdLow = (uint16_t)(id_register & 0xFFFFU);
  filter->FilterMaskIdHigh = (uint16_t)(mask_register >> 16);
  filter->FilterMaskIdLow = (uint16_t)(mask_register & 0xFFFFU);
}

static HAL_StatusTypeDef syncFilters(can_bus_t *bus) {
  HAL_StatusTypeDef result = HAL_OK;
  for (uint8_t i = 0; i < CAN_SUBSCRIPTION_COUNT && result == HAL_OK; ++i) {
    CAN_FilterTypeDef filter = {0};
    filter.FilterBank = (uint32_t)(bus->bankBase + i);
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.SlaveStartFilterBank = CAN_CLIENT_BANK;
    filter.FilterActivation = i < bus->count ? CAN_FILTER_ENABLE : CAN_FILTER_DISABLE;
    if (i < bus->count) {
      packFilter(&bus->subscriptions[i], &filter);
    }
    result = HAL_CAN_ConfigFilter(bus->handle, &filter);
  }
  return result;
}

static HAL_StatusTypeDef startBus(can_bus_t *bus) {
  if (bus->handle->State == HAL_CAN_STATE_ERROR) {
    /* Init 可从 ERROR 恢复，且不会再次调用 MSP 或复位 CAN1/CAN2 共享资源。
     * 恢复期间停用本路通知；HAL 等待保留在临界区外。 */
    bus->handle->Instance->IER = 0U;
    if (HAL_CAN_Init(bus->handle) != HAL_OK)
      return HAL_ERROR;
  }
  HAL_StatusTypeDef result = syncFilters(bus);
  if (result == HAL_OK) {
    result = HAL_CAN_ActivateNotification(bus->handle, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN |
                                                           CAN_IT_ERROR | CAN_IT_BUSOFF | CAN_IT_LAST_ERROR_CODE);
  }
  if (result == HAL_OK) {
    result = HAL_CAN_Start(bus->handle);
  }
  return result;
}

void can_subscribe(can_t bus, uint32_t id, uint32_t mask, can_callback_t callback, void *context) {
  if ((unsigned)bus >= CAN_COUNT || !callback)
    panic("CAN fatal error");
  const bool extended = (id & CAN_EFF_FLAG) != 0U;
  const uint32_t id_limit = extended ? CAN_EFF_FLAG | CAN_EFF_MASK : CAN_SFF_MASK;
  /* id 决定帧类型，mask 仅包含该类型 ID 值域内的数值位。 */
  const uint32_t mask_limit = extended ? CAN_EFF_MASK : CAN_SFF_MASK;
  if (id > id_limit || mask > mask_limit || !mask)
    panic("CAN fatal error");

  can_bus_t *state = &buses[bus];
  vTaskSuspendAll();
  if (state->count == CAN_SUBSCRIPTION_COUNT) {
    panic("CAN fatal error");
  }
  state->subscriptions[state->count].id = id;
  state->subscriptions[state->count].mask = mask;
  state->subscriptions[state->count].fn = callback;
  state->subscriptions[state->count].context = context;
  state->count++;
  state->filtersDirty = true;
  (void)xTaskResumeAll();
  xTaskNotifyGive(txWorker);
}

static latest_t *findLatest(can_t bus, uint32_t id) {
  for (unsigned i = 0; i < buses[bus].latestCount; ++i) {
    if (buses[bus].latest[i].frame.id == id)
      return &buses[bus].latest[i];
  }
  return NULL;
}

void can_claimEndpoint(can_t bus, uint16_t feedbackId, uint16_t commandId, uint16_t commandMask, const void *owner) {
  if ((unsigned)bus >= CAN_COUNT || feedbackId > CAN_SFF_MASK || commandId > CAN_SFF_MASK)
    panic("CAN endpoint invalid/self echo");
  if (!commandMask || commandMask > CAN_SFF_MASK || !owner)
    panic("CAN endpoint invalid/self echo");
  if (((feedbackId ^ commandId) & commandMask) == 0U)
    panic("CAN endpoint invalid/self echo");
  vTaskSuspendAll();
  can_bus_t *state = &buses[bus];
  if (state->endpointCount == 8U)
    panic("CAN endpoint budget");
  for (unsigned i = 0; i < state->endpointCount; ++i) {
    const endpoint_t *other = &state->endpoints[i];
    if (feedbackId == other->feedbackId)
      panic("CAN endpoint Rx conflict");
    if (((feedbackId ^ other->commandId) & other->commandMask) == 0U)
      panic("CAN endpoint Rx conflict");
    if (((other->feedbackId ^ commandId) & commandMask) == 0U)
      panic("CAN endpoint Rx conflict");
    bool commandOverlap = ((commandId ^ other->commandId) & commandMask & other->commandMask) == 0U;
    if (commandOverlap) {
      if (owner != other->owner || commandId != other->commandId || commandMask != other->commandMask)
        panic("CAN endpoint Tx conflict");
    }
  }
  state->endpoints[state->endpointCount++] = (endpoint_t){feedbackId, commandId, commandMask, owner};
  (void)xTaskResumeAll();
}

void can_reserveLatest(can_t bus, uint32_t id) {
  if ((unsigned)bus >= CAN_COUNT)
    panic("CAN latest invalid ID");
  const uint32_t idLimit = (id & CAN_EFF_FLAG) ? (CAN_EFF_FLAG | CAN_EFF_MASK) : CAN_SFF_MASK;
  if (id > idLimit)
    panic("CAN latest invalid ID");
  vTaskSuspendAll();
  if (findLatest(bus, id) || buses[bus].latestCount == 8U)
    panic("CAN latest budget/duplicate");
  buses[bus].latest[buses[bus].latestCount++].frame.id = id;
  (void)xTaskResumeAll();
}

int can_sendLatest(can_t bus, const can_frame_t *frame, uint32_t expiresAt_ms) {
  if ((unsigned)bus >= CAN_COUNT || !frame || frame->length > 8U)
    panic("CAN latest invalid frame");
  taskENTER_CRITICAL();
  latest_t *slot = findLatest(bus, frame->id);
  if (!slot)
    panic("CAN latest not reserved");
  if (slot->pending) {
    can_stats[bus].tx_dropped++;
  }
  slot->pending = false;
  if (!buses[bus].running || (int32_t)(expiresAt_ms - xTaskGetTickCount()) <= 0) {
    can_stats[bus].tx_dropped++;
    taskEXIT_CRITICAL();
    return -1;
  }
  slot->frame = *frame;
  slot->expiresAt_ms = expiresAt_ms;
  slot->pending = true;
  taskEXIT_CRITICAL();
  xTaskNotifyGive(txWorker);
  return 0;
}

void can_cancelLatest(can_t bus, uint32_t id) {
  if ((unsigned)bus >= CAN_COUNT)
    panic("CAN latest invalid bus");
  taskENTER_CRITICAL();
  latest_t *slot = findLatest(bus, id);
  if (!slot)
    panic("CAN latest not reserved");
  if (slot->pending) {
    can_stats[bus].tx_dropped++;
  }
  slot->pending = false;
  taskEXIT_CRITICAL();
}

int can_send(can_t bus, const can_frame_t *frame) {
  if ((unsigned)bus >= CAN_COUNT || !frame || frame->length > 8U)
    panic("CAN fatal error");
  const bool extended = (frame->id & CAN_EFF_FLAG) != 0U;
  if (frame->id > (extended ? CAN_EFF_FLAG | CAN_EFF_MASK : CAN_SFF_MASK))
    panic("CAN fatal error");

  taskENTER_CRITICAL();
  if (findLatest(bus, frame->id))
    panic("CAN ID owned by latest slot");
  bool running = buses[bus].running;
  taskEXIT_CRITICAL();
  if (!running) {
    taskENTER_CRITICAL();
    can_stats[bus].tx_dropped++;
    taskEXIT_CRITICAL();
    return -1;
  }

  QueueHandle_t queue = buses[bus].txQueue;

  if (xQueueSendToBack(queue, frame, 0) == pdPASS) {
    xTaskNotifyGive(txWorker);
    return 0;
  }
  taskENTER_CRITICAL();
  can_stats[bus].tx_dropped++;
  taskEXIT_CRITICAL();
  return -1;
}

/* 分发阶段逐帧匹配；硬件过滤器只是加速，掩码语义以此处为准。 */
static void processRx(void) {
  can_rx_event_t event;
  for (unsigned i = 0; i < CAN_RX_BATCH; ++i) {
    if (xQueueReceive(rxQueue, &event, i == 0U ? portMAX_DELAY : 0U) != pdPASS)
      break;
    if ((unsigned)event.bus >= CAN_COUNT)
      panic("CAN fatal error");
    can_bus_t *bus = &buses[event.bus];
    can_stats[event.bus].received++;
    for (uint8_t s = 0; s < bus->count; ++s) {
      const subscription_t *subscription = &bus->subscriptions[s];
      if (((event.frame.id ^ subscription->id) & (CAN_EFF_FLAG | subscription->mask)) == 0U) {
        subscription->fn(event.bus, &event.frame, event.receivedAt_ms, subscription->context);
      }
    }
  }
}

/* 最多扫描 8 个槽；每槽临界区只覆盖快照校验与无等待的硬件邮箱提交。 */
static void processLatest(can_bus_t *bus) {
  for (unsigned n = 0; n < bus->latestCount; ++n) {
    taskENTER_CRITICAL();
    if (!HAL_CAN_GetTxMailboxesFreeLevel(bus->handle)) {
      taskEXIT_CRITICAL();
      return;
    }
    unsigned i = bus->latestCursor;
    bus->latestCursor = (uint8_t)((i + 1U) % bus->latestCount);
    latest_t *slot = &bus->latest[i];
    if (!slot->pending) {
      taskEXIT_CRITICAL();
      continue;
    }
    unsigned index = (unsigned)(bus - buses);
    if ((int32_t)(slot->expiresAt_ms - xTaskGetTickCount()) <= 0) {
      slot->pending = false;
      can_stats[index].tx_dropped++;
      taskEXIT_CRITICAL();
      continue;
    }
    const can_frame_t *frame = &slot->frame;
    bool extended = (frame->id & CAN_EFF_FLAG) != 0U;
    CAN_TxHeaderTypeDef header = {0};
    header.IDE = extended ? CAN_ID_EXT : CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = frame->length;
    if (extended) {
      header.ExtId = frame->id & CAN_EFF_MASK;
    } else {
      header.StdId = frame->id;
    }
    uint32_t mailbox;
    HAL_StatusTypeDef status = HAL_CAN_AddTxMessage(bus->handle, &header, (uint8_t *)frame->data, &mailbox);
    slot->pending = false;
    if (status == HAL_OK) {
      can_stats[index].transmitted++;
    } else {
      can_stats[index].errors++;
      can_stats[index].tx_dropped++;
    }
    taskEXIT_CRITICAL();
  }
}

static void processTx(can_bus_t *bus) {
  processLatest(bus);
  QueueHandle_t queue = bus->txQueue;
  while (HAL_CAN_GetTxMailboxesFreeLevel(bus->handle)) {
    can_frame_t frame;
    if (xQueueReceive(queue, &frame, 0) != pdPASS)
      return;

    const bool extended = (frame.id & CAN_EFF_FLAG) != 0U;
    CAN_TxHeaderTypeDef header = {0};
    header.IDE = extended ? CAN_ID_EXT : CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = frame.length;
    if (extended) {
      header.ExtId = frame.id & CAN_EFF_MASK;
    } else {
      header.StdId = frame.id & CAN_SFF_MASK;
    }

    uint32_t mailbox;
    HAL_StatusTypeDef status = HAL_CAN_AddTxMessage(bus->handle, &header, (uint8_t *)frame.data, &mailbox);
    taskENTER_CRITICAL();
    if (status == HAL_OK) {
      can_stats[(unsigned)(bus - buses)].transmitted++;
    } else {
      can_stats[(unsigned)(bus - buses)].errors++;
      can_stats[(unsigned)(bus - buses)].tx_dropped++;
    }
    taskEXIT_CRITICAL();
    if (status != HAL_OK)
      return;
  }
}

static void processBus(unsigned index, uint32_t now_ms) {
  can_bus_t *bus = &buses[index];
  /* 快照控制状态，再在锁外执行可能等待的 HAL 操作。 */
  taskENTER_CRITICAL();
  bool running = bus->running;
  bool attempted = bus->startAttempted;
  uint32_t lastAttempt_ms = bus->lastStart_ms;
  bool dirty = bus->filtersDirty;
  uint8_t count = bus->count;
  taskEXIT_CRITICAL();

  if (!running) {
    /* Start 的 INAK 清除不代表 bus-off 恢复完成；保留监听态等待 BOFF 清除。 */
    if (bus->handle->State == HAL_CAN_STATE_LISTENING) {
      if (!(bus->handle->Instance->ESR & CAN_ESR_BOFF)) {
        taskENTER_CRITICAL();
        bus->handle->ErrorCode &= ~HAL_CAN_ERROR_BOF;
        bus->running = true;
        taskEXIT_CRITICAL();
      } else if ((uint32_t)(now_ms - lastAttempt_ms) >= CAN_RECOVERY_TIMEOUT_MS) {
        taskENTER_CRITICAL();
        bus->startAttempted = true;
        bus->lastStart_ms = now_ms;
        taskEXIT_CRITICAL();
        if (HAL_CAN_Stop(bus->handle) != HAL_OK) {
          taskENTER_CRITICAL();
          can_stats[index].errors++;
          taskEXIT_CRITICAL();
        }
      }
      return;
    }
    if (attempted && (uint32_t)(now_ms - lastAttempt_ms) < CAN_RETRY_INTERVAL_MS)
      return;
    HAL_StatusTypeDef status = startBus(bus);
    taskENTER_CRITICAL();
    bus->running = status == HAL_OK && !(bus->handle->Instance->ESR & CAN_ESR_BOFF);
    bus->startAttempted = status != HAL_OK;
    bus->lastStart_ms = now_ms;
    /* 同步期间若有并发订阅变更（count 增长并置 dirty），保留 dirty 由后续轮次重同步。 */
    if (status == HAL_OK && bus->count == count) {
      bus->filtersDirty = false;
    }
    if (status != HAL_OK) {
      can_stats[index].errors++;
    }
    taskEXIT_CRITICAL();
    return;
  }

  /* 使用当前硬件状态；ErrorCode 的历史 BOF 位不能表示恢复是否完成。 */
  if (bus->handle->Instance->ESR & CAN_ESR_BOFF) {
    taskENTER_CRITICAL();
    bus->running = false;
    for (unsigned i = 0; i < bus->latestCount; ++i) {
      if (bus->latest[i].pending) {
        can_stats[index].tx_dropped++;
      }
      bus->latest[i].pending = false;
    }
    bus->startAttempted = true;
    bus->lastStart_ms = now_ms;
    bus->filtersDirty = true;
    can_stats[index].errors++;
    taskEXIT_CRITICAL();
    /* 先拒绝新提交。Stop 超时也保持离线，下一次重试从 ERROR 重新初始化。 */
    if (HAL_CAN_Stop(bus->handle) != HAL_OK) {
      taskENTER_CRITICAL();
      can_stats[index].errors++;
      taskEXIT_CRITICAL();
    }
    return;
  }

  if (dirty) {
    HAL_StatusTypeDef result = syncFilters(bus);
    taskENTER_CRITICAL();
    if (result != HAL_OK) {
      can_stats[index].errors++;
    }
    /* syncFilters 按订阅表快照重写期间新订阅可能到达：count 变化即保留 dirty，下轮重跑。 */
    if (result == HAL_OK && bus->count == count) {
      bus->filtersDirty = false;
    }
    taskEXIT_CRITICAL();
    return;
  }

  processTx(bus);
}

static void receiveTask(void *argument) {
  (void)argument;
  for (;;) {
    processRx();
    /* 每批最多 8 帧；持续满载时也给控制和发送留下运行窗口。 */
    vTaskDelay(1);
  }
}

static void transmitTask(void *argument) {
  (void)argument;
  for (;;) {
    uint32_t now_ms = HAL_GetTick();
    for (unsigned bus = 0; bus < CAN_COUNT; ++bus) {
      processBus(bus, now_ms);
    }
    /* 提交唤醒；邮箱释放、过滤器及总线恢复仍每 1 ms 重查。 */
    (void)ulTaskNotifyTake(pdTRUE, 1U);
  }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *handle) {
  for (unsigned index = 0; index < CAN_COUNT; ++index) {
    if (buses[index].handle != handle)
      continue;
    while (HAL_CAN_GetRxFifoFillLevel(handle, CAN_RX_FIFO0)) {
      CAN_RxHeaderTypeDef header;
      uint8_t data[8];
      if (HAL_CAN_GetRxMessage(handle, CAN_RX_FIFO0, &header, data) != HAL_OK) {
        can_stats[index].errors++;
        break;
      }
      if (header.RTR != CAN_RTR_DATA || header.DLC > 8U)
        continue;

      can_rx_event_t event = {.bus = (can_t)index, .frame = {0}};
      event.receivedAt_ms = xTaskGetTickCountFromISR();
      event.frame.length = (uint8_t)header.DLC;
      event.frame.id = header.IDE == CAN_ID_EXT ? CAN_EFF_ID(header.ExtId) : CAN_SFF_ID(header.StdId);
      for (uint8_t i = 0; i < event.frame.length; ++i) {
        event.frame.data[i] = data[i];
      }
      /* 静态队列必须已创建；正常运行时只允许队满丢弃。 */
      BaseType_t wake = pdFALSE;
      BaseType_t queued = xQueueSendToBackFromISR(rxQueue, &event, &wake);
      portYIELD_FROM_ISR(wake);
      if (queued != pdPASS) {
        can_stats[index].rx_lost_at_ms = xTaskGetTickCountFromISR();
        can_stats[index].rx_lost++;
      }
    }
    return;
  }
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *handle) {
  for (unsigned index = 0; index < CAN_COUNT; ++index) {
    if (buses[index].handle == handle) {
      can_stats[index].hal_error_code |= handle->ErrorCode;
      /* 本路只挂 FIFO0：溢出在此回调可见（ErrorCode 置 FOV0），数据已丢，与队列满丢弃同义计数。 */
      if (handle->ErrorCode & HAL_CAN_ERROR_RX_FOV0) {
        can_stats[index].rx_lost_at_ms = xTaskGetTickCountFromISR();
        can_stats[index].rx_lost++;
        /* HAL 累积 ErrorCode；消费本次溢出，保留 BOF 供任务恢复和其他诊断位。
         * 同一路 CAN 的 RX0/SCE IRQ 同优先级，不会嵌套执行此回调。 */
        handle->ErrorCode &= ~HAL_CAN_ERROR_RX_FOV0;
      }
      can_stats[index].errors++;
      return;
    }
  }
}
