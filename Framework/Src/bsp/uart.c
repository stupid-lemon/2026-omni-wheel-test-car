#include "bsp/uart.h"

#include "FreeRTOS.h"
#include "main.h"
#include "queue.h"
#include "task.h"
#include <string.h>

#include "algorithm/ringbuffer.h"
#include "core/panic.h"

extern UART_HandleTypeDef huart1, huart3, huart6;

/* Rx 批次契约见 uart.h；任务自动启动 DMA，失败重试。
 * Tx 索引队列深 4，静态槽 5（队列 + 在途独占缓冲）。DBUS 9 位字长含偶校验，HAL 交付有效 8 位字节。
 * USART1/3/6 IRQ 已由 CubeMX 生成，勿重复定义。 */

#define UART_TX_QUEUE_DEPTH 4U
#define UART_TX_SLOT_COUNT (UART_TX_QUEUE_DEPTH + 1U)
#define UART_TX_NO_SLOT UINT8_MAX
#define UART_RX_BATCH_MAX 128U
#define UART_RX_DMA_SIZE 256U
#define UART_RX_RING_SIZE 512U
#define UART_RX_BATCH_CAPACITY 32U
#define UART_RX_FRAME_MAX 32U
#define UART_RX_FRAME_CAPACITY (UART_RX_RING_SIZE / UART_RX_FRAME_MAX)

/** @cond UART_INTERNAL */
/** UART 静态发送槽中的数据包。 */
typedef struct {
  uint16_t length;           /**< 有效发送字节数。 */
  uint8_t data[UART_TX_MAX]; /**< 发送数据副本。 */
} uart_tx_request_t;

/** 单路 UART 的接收状态与发送槽所有权。 */
typedef struct {
  uart_callback_t fn;         /**< 任务接收回调。 */
  void *context;              /**< 调用方提供的回调上下文。 */
  UART_HandleTypeDef *handle; /**< HAL UART 句柄。 */
  IRQn_Type irq;              /**< USART 中断编号。 */
  ringbuffer_t rx;            /**< SPSC 接收字节缓冲。 */
  struct {
    uint32_t receivedAt_ms;
    uint16_t remaining;
  } rxBatches[UART_RX_BATCH_CAPACITY];
  volatile uint32_t rxBatchHead; /**< ISR 发布批次，通信任务消费。 */
  volatile uint32_t rxBatchTail;
  uint8_t rxDma[UART_RX_DMA_SIZE]; /**< 循环 DMA 接收缓冲。 */
  uint32_t frameBaudRate;
  uint16_t frameLength;
  unsigned char frameEvenParity;
  unsigned char frameConfigured;
  unsigned char discardFrame;
  uint16_t rxDmaPosition;          /**< 上次搬运后的 DMA 位置。 */
  volatile unsigned char rxArmed;           /**< DMA 接收是否已启动。 */
  volatile uint8_t txActiveSlot;   /**< 在途发送独占的槽索引。 */
  QueueHandle_t txQueue;
  StaticQueue_t txQueue_cb;
  uint8_t txQueue_buffer[UART_TX_QUEUE_DEPTH * sizeof(uint8_t)];
  /** SPSC 接收数据区。 */
  uint8_t rxStorage[UART_RX_RING_SIZE];
} uart_port_t;
/** @endcond */

static uart_port_t ports[UART_COUNT] = {
    {.handle = &huart6, .irq = USART6_IRQn, .txActiveSlot = UART_TX_NO_SLOT},
    {.handle = &huart1, .irq = USART1_IRQn, .txActiveSlot = UART_TX_NO_SLOT},
    {.handle = &huart3, .irq = USART3_IRQn, .txActiveSlot = UART_TX_NO_SLOT},
};

static uart_tx_request_t txSlots[UART_COUNT][UART_TX_SLOT_COUNT];
static int txSlotUsed[UART_COUNT][UART_TX_SLOT_COUNT];

volatile uart_stats_t uart_stats[UART_COUNT];

static TaskHandle_t txWorker;

static void receiveTask(void *argument);
static void transmitTask(void *argument);

void uart_init(void) {
  for (unsigned port = 0; port < UART_COUNT; ++port) {
    ports[port].txQueue =
        xQueueCreateStatic(UART_TX_QUEUE_DEPTH, sizeof(uint8_t), ports[port].txQueue_buffer, &ports[port].txQueue_cb);
    if (!ports[port].txQueue)
      panic("UART Tx queue creation failed");
    ringbuffer_create(&ports[port].rx, ports[port].rxStorage, sizeof(ports[port].rxStorage));
    if (!ports[port].handle->hdmarx)
      panic("UART fatal error");
    if (ports[port].handle->hdmarx->Init.Mode != DMA_CIRCULAR)
      panic("UART fatal error");
    if (ports[port].handle->hdmarx->Init.MemDataAlignment != DMA_MDATAALIGN_BYTE ||
        ports[port].handle->hdmarx->Init.PeriphDataAlignment != DMA_PDATAALIGN_BYTE)
      panic("UART fatal error");
    HAL_NVIC_SetPriority(ports[port].irq, 5, 0);
    HAL_NVIC_EnableIRQ(ports[port].irq);
  }
  vTaskSuspendAll();
  if (xTaskCreate(receiveTask, "uartRx", 512U, NULL, 40, NULL) != pdPASS ||
      xTaskCreate(transmitTask, "uartTx", 512U, NULL, 16, &txWorker) != pdPASS)
    panic("UART task creation failed");
  (void)xTaskResumeAll();
}

void uart_subscribe(uart_t port, uart_callback_t callback, void *context) {
  if ((unsigned)port >= UART_COUNT || !callback)
    panic("UART fatal error");
  taskENTER_CRITICAL();
  if (ports[port].fn != NULL) {
    panic("UART fatal error");
  }
  /* 注册前没有消费者；在发布回调前丢弃软件环中已有字节，不改生产者的 head/dropped。
   * ISR 与其他任务被本来就需要的注册临界区排除；发布后 tail 只由通信任务更新。 */
  (void)ringbuffer_clear(&ports[port].rx);
  ports[port].rxBatchTail = ports[port].rxBatchHead;
  if (ports[port].rxArmed) {
    uint16_t remaining = (uint16_t)__HAL_DMA_GET_COUNTER(ports[port].handle->hdmarx);
    ports[port].rxDmaPosition = (uint16_t)((UART_RX_DMA_SIZE - remaining) % UART_RX_DMA_SIZE);
  }
  ports[port].fn = callback;
  ports[port].context = context;
  taskEXIT_CRITICAL();
}

void uart_subscribeFrame(uart_t port, uint32_t baudRate, uart_frame_format_t format, uint16_t frameLength,
                         uart_callback_t callback, void *context) {
  if ((unsigned)port >= UART_COUNT || !baudRate || (unsigned)format > UART_FRAME_8E2 || !frameLength ||
      frameLength > UART_RX_FRAME_MAX || !callback)
    panic("UART invalid frame subscription");

  taskENTER_CRITICAL();
  uart_port_t *state = &ports[port];
  if (state->fn || state->txActiveSlot != UART_TX_NO_SLOT || uxQueueMessagesWaiting(state->txQueue))
    panic("UART frame port already in use");

  state->rxArmed = 0;
  (void)ringbuffer_clear(&state->rx);
  state->rxBatchTail = state->rxBatchHead;
  state->frameBaudRate = baudRate;
  state->frameEvenParity = format == UART_FRAME_8E2;
  state->frameLength = frameLength;
  state->context = context;
  state->fn = callback;
  taskEXIT_CRITICAL();
}

int uart_write(uart_t port, const uint8_t *data, uint16_t length) {
  if ((unsigned)port >= UART_COUNT || port == UART_DBUS || ports[port].frameLength)
    panic("UART fatal error");
  if (!data || !length || length > UART_TX_MAX)
    panic("UART fatal error");
  QueueHandle_t queue = ports[port].txQueue;

  /* 先预留独占发送槽，再复制数据并提交槽索引。 */
  uint8_t slot = UART_TX_NO_SLOT;
  taskENTER_CRITICAL();
  for (uint8_t i = 0; i < UART_TX_SLOT_COUNT; ++i) {
    if (!txSlotUsed[port][i]) {
      txSlotUsed[port][i] = 1;
      slot = i;
      break;
    }
  }
  taskEXIT_CRITICAL();
  if (slot == UART_TX_NO_SLOT) {
    goto dropped;
  }

  txSlots[port][slot].length = length;
  memcpy(txSlots[port][slot].data, data, length);
  if (xQueueSendToBack(queue, &slot, 0) == pdPASS) {
    xTaskNotifyGive(txWorker);
    return 0;
  }

  taskENTER_CRITICAL();
  txSlotUsed[port][slot] = 0;
  taskEXIT_CRITICAL();

dropped:
  taskENTER_CRITICAL();
  uart_stats[port].tx_dropped++;
  taskEXIT_CRITICAL();
  return -1;
}

static void configureFrameRx(unsigned index) {
  uart_port_t *port = &ports[index];
  UART_HandleTypeDef *handle = port->handle;

  taskENTER_CRITICAL();
  port->rxArmed = 0;
  taskEXIT_CRITICAL();
  if (HAL_UART_AbortReceive(handle) != HAL_OK)
    panic("UART frame Rx abort failed");
  if (HAL_DMA_GetState(handle->hdmarx) == HAL_DMA_STATE_BUSY && HAL_DMA_Abort(handle->hdmarx) != HAL_OK)
    panic("UART frame DMA abort failed");

  handle->hdmarx->Init.Mode = DMA_NORMAL;
  if (HAL_DMA_Init(handle->hdmarx) != HAL_OK)
    panic("UART frame DMA configuration failed");
  handle->Init.BaudRate = port->frameBaudRate;
  handle->Init.WordLength = port->frameEvenParity ? UART_WORDLENGTH_9B : UART_WORDLENGTH_8B;
  handle->Init.Parity = port->frameEvenParity ? UART_PARITY_EVEN : UART_PARITY_NONE;
  handle->Init.StopBits = port->frameEvenParity ? UART_STOPBITS_2 : UART_STOPBITS_1;
  handle->Init.Mode = UART_MODE_RX;
  if (HAL_UART_Init(handle) != HAL_OK)
    panic("UART frame configuration failed");
  port->frameConfigured = 1;
}

static void armFrameRx(unsigned index) {
  uart_port_t *port = &ports[index];
  /* One extra byte distinguishes an oversized burst from a complete frame. */
  HAL_StatusTypeDef status =
      HAL_UARTEx_ReceiveToIdle_DMA(port->handle, port->rxDma, (uint16_t)(port->frameLength + 1U));
  port->rxArmed = status == HAL_OK;
  if (port->rxArmed)
    __HAL_DMA_DISABLE_IT(port->handle->hdmarx, DMA_IT_HT);
  else
    uart_stats[index].rx_arm_failures++;
}

/* DMA 启动可失败，Rx 任务每轮重试并计数。 */
static void armRx(unsigned index) {
  if (ports[index].frameLength && !ports[index].frameConfigured)
    configureFrameRx(index);
  UART_HandleTypeDef *handle = ports[index].handle;
  /* DME 错误会结束 UART 接收，但循环 DMA 仍可能 BUSY/锁定。
   * 仅 Rx 任务负责重挂；同步中止必须在临界区外，允许 HAL 超时节拍推进。
   * AbortReceive 不触碰正在进行的 IT 发送或其缓冲。 */
  if (!ports[index].rxArmed && HAL_DMA_GetState(handle->hdmarx) == HAL_DMA_STATE_BUSY) {
    if (HAL_UART_AbortReceive(handle) != HAL_OK)
      panic("UART Rx abort failed");
    /* DMAR 已清零时 HAL_UART_AbortReceive 不处理中止 DMA。 */
    if (HAL_DMA_GetState(handle->hdmarx) == HAL_DMA_STATE_BUSY && HAL_DMA_Abort(handle->hdmarx) != HAL_OK)
      panic("UART Rx DMA abort failed");
  }
  taskENTER_CRITICAL();
  if (ports[index].rxArmed) {
    taskEXIT_CRITICAL();
    return;
  }
  if (ports[index].frameLength) {
    armFrameRx(index);
    taskEXIT_CRITICAL();
    return;
  }
  ports[index].rxDmaPosition = 0;
  HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(handle, ports[index].rxDma, UART_RX_DMA_SIZE);
  ports[index].rxArmed = status == HAL_OK;
  if (!ports[index].rxArmed) {
    uart_stats[index].rx_arm_failures++;
  }
  taskEXIT_CRITICAL();
}

static void startTx(unsigned index) {
  if (ports[index].txActiveSlot != UART_TX_NO_SLOT)
    return;

  uint8_t slot;
  QueueHandle_t queue = ports[index].txQueue;
  if (xQueueReceive(queue, &slot, 0) != pdPASS)
    return;

  if (slot >= UART_TX_SLOT_COUNT || !txSlotUsed[index][slot])
    panic("UART fatal error");
  taskENTER_CRITICAL();
  ports[index].txActiveSlot = slot;
  /* 发布槽、启动 HAL 与计数须连续完成：Rx 错误 ISR 在 HAL 尚未置 BUSY_TX 时
   * 会释放该槽；Tx 完成 ISR 也可能在统计读取 length 前释放并让其他任务复用。
   * Transmit_IT 只设置状态/指针并开启 TXE，不等待实际发送，不在此复制数据。 */
  HAL_StatusTypeDef status =
      HAL_UART_Transmit_IT(ports[index].handle, txSlots[index][slot].data, txSlots[index][slot].length);
  if (status == HAL_OK) {
    uart_stats[index].transmitted += txSlots[index][slot].length;
  } else {
    ports[index].txActiveSlot = UART_TX_NO_SLOT;
    txSlotUsed[index][slot] = 0;
    uart_stats[index].errors++;
    uart_stats[index].tx_dropped++;
  }
  taskEXIT_CRITICAL();
}

static void deliverFrames(unsigned index) {
  uart_port_t *port = &ports[index];
  uint8_t frame[UART_RX_FRAME_MAX];
  uint32_t head = port->rxBatchHead;
  while (port->rxBatchTail != head) {
    uint32_t tail = port->rxBatchTail;
    unsigned slot = tail % UART_RX_FRAME_CAPACITY;
    memcpy(frame, &port->rxStorage[slot * UART_RX_FRAME_MAX], port->frameLength);
    uint32_t receivedAt_ms = port->rxBatches[slot].receivedAt_ms;
    port->rxBatchTail = tail + 1U;
    uart_stats[index].received += port->frameLength;
    port->fn((uart_t)index, frame, port->frameLength, receivedAt_ms, port->context);
  }
}

/* 保留 ISR 批次边界与时间；一个批次可分多次回调，字节流不承诺协议帧边界。 */
static void deliverRx(unsigned index) {
  uart_callback_t fn = ports[index].fn;
  if (!fn)
    return;

  uint8_t batch[UART_RX_BATCH_MAX];
  uart_port_t *port = &ports[index];
  size_t budget = sizeof(batch);
  while (budget && port->rxBatchTail != port->rxBatchHead) {
    unsigned i = port->rxBatchTail % UART_RX_BATCH_CAPACITY;
    size_t capacity = port->rxBatches[i].remaining;
    if (capacity > budget) {
      capacity = budget;
    }
    size_t count = ringbuffer_read(&port->rx, batch, capacity);
    if (count != capacity)
      panic("UART Rx batch damaged");
    uint32_t receivedAt_ms = port->rxBatches[i].receivedAt_ms;
    port->rxBatches[i].remaining -= (uint16_t)count;
    if (!port->rxBatches[i].remaining) {
      ++port->rxBatchTail;
    }
    uart_stats[index].received += (uint32_t)count;
    budget -= count;
    fn((uart_t)index, batch, (uint16_t)count, receivedAt_ms, port->context);
  }
}

static void receiveTask(void *argument) {
  (void)argument;

  for (;;) {
    for (unsigned port = 0; port < UART_COUNT; ++port) {
      armRx(port);
      if (ports[port].frameLength)
        deliverFrames(port);
      else
        deliverRx(port);
    }
    vTaskDelay(1);
  }
}

static void transmitTask(void *argument) {
  (void)argument;
  for (;;) {
    for (unsigned port = 0; port < UART_COUNT; ++port) {
      startTx(port);
    }
    (void)ulTaskNotifyTake(pdTRUE, 1U);
  }
}

static void frameRxEvent(unsigned index, uint16_t size) {
  uart_port_t *port = &ports[index];
  HAL_UART_RxEventTypeTypeDef event = HAL_UARTEx_GetRxEventType(port->handle);
  if (event == HAL_UART_RXEVENT_HT)
    return;

  port->rxArmed = 0;
  if (event == HAL_UART_RXEVENT_IDLE && !port->discardFrame && size == port->frameLength) {
    uint32_t head = port->rxBatchHead;
    if ((uint32_t)(head - port->rxBatchTail) < UART_RX_FRAME_CAPACITY) {
      unsigned slot = head % UART_RX_FRAME_CAPACITY;
      memcpy(&port->rxStorage[slot * UART_RX_FRAME_MAX], port->rxDma, size);
      port->rxBatches[slot].receivedAt_ms = xTaskGetTickCountFromISR();
      port->rxBatchHead = head + 1U;
    } else {
      uart_stats[index].dropped += size;
    }
  } else {
    uart_stats[index].dropped += size;
  }
  /* After a full DMA window, wait for a gap before accepting another frame. */
  port->discardFrame = event == HAL_UART_RXEVENT_TC;
  armFrameRx(index);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *handle, uint16_t size) {
  for (unsigned i = 0; i < UART_COUNT; ++i) {
    if (ports[i].handle != handle)
      continue;
    if (!ports[i].rxArmed)
      return; /* 不交付错误后、重新挂接前的旧 DMA 事件。 */
    if (ports[i].frameLength) {
      frameRxEvent(i, size);
      return;
    }
    uint16_t pos = (uint16_t)((UART_RX_DMA_SIZE - __HAL_DMA_GET_COUNTER(handle->hdmarx)) % UART_RX_DMA_SIZE);
    uint16_t old = ports[i].rxDmaPosition;
    size_t length = (pos + UART_RX_DMA_SIZE - old) % UART_RX_DMA_SIZE;
    if (!length)
      return;
    /* 描述符和字节环共同保留本次中断的批次边界。 */
    uint32_t head = ports[i].rxBatchHead;
    if ((uint32_t)(head - ports[i].rxBatchTail) == UART_RX_BATCH_CAPACITY) {
      uart_stats[i].dropped += (uint32_t)length;
      ports[i].rxDmaPosition = pos;
      return;
    }
    uint32_t receivedAt_ms = xTaskGetTickCountFromISR();
    size_t written = 0;
    if (pos < old) {
      written = ringbuffer_write(&ports[i].rx, &ports[i].rxDma[old], UART_RX_DMA_SIZE - old);
      old = 0;
    }
    if (pos > old) {
      written += ringbuffer_write(&ports[i].rx, &ports[i].rxDma[old], pos - old);
    }
    ports[i].rxDmaPosition = pos;
    uart_stats[i].dropped += (uint32_t)(length - written);
    if (written) {
      unsigned batch = head % UART_RX_BATCH_CAPACITY;
      ports[i].rxBatches[batch].receivedAt_ms = receivedAt_ms;
      ports[i].rxBatches[batch].remaining = (uint16_t)written;
      ports[i].rxBatchHead = head + 1U;
    }
    return;
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *handle) {
  for (unsigned i = 0; i < UART_COUNT; ++i) {
    if (ports[i].handle != handle)
      continue;
    uint32_t key = taskENTER_CRITICAL_FROM_ISR();
    if (ports[i].txActiveSlot != UART_TX_NO_SLOT) {
      txSlotUsed[i][ports[i].txActiveSlot] = 0;
      ports[i].txActiveSlot = UART_TX_NO_SLOT;
    }
    taskEXIT_CRITICAL_FROM_ISR(key);
    BaseType_t wake = pdFALSE;
    vTaskNotifyGiveFromISR(txWorker, &wake);
    portYIELD_FROM_ISR(wake);
    return;
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *handle) {
  for (unsigned i = 0; i < UART_COUNT; ++i) {
    if (ports[i].handle != handle)
      continue;
    uart_stats[i].errors++;
    /* 接收错误由 Rx 线程重挂；发送槽仍由 Tx/ISR 管理。 */
    ports[i].rxArmed = handle->RxState == HAL_UART_STATE_BUSY_RX;
    if (handle->gState != HAL_UART_STATE_BUSY_TX) {
      if (ports[i].txActiveSlot != UART_TX_NO_SLOT) {
        txSlotUsed[i][ports[i].txActiveSlot] = 0;
        ports[i].txActiveSlot = UART_TX_NO_SLOT;
      }
    }
    return;
  }
}
