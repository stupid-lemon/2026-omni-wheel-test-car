#include "remote/remote.h"

#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

#include "debug/log.h"

#define REMOTE_TIMEOUT_MS 100U
#define REMOTE_TASK_STACK_WORDS 512U
#define REMOTE_TASK_PERIOD_MS 1U
#define REMOTE_BATCH_SIZE 128U
#define REMOTE_BATCH_CAPACITY 4U

/** 一次发布的状态与时效。 */
typedef struct {
  uint32_t receivedAt_ms; /**< 完成帧所属批次的 UART ISR 毫秒时间。 */
  remote_status_t status; /**< 协议报告的状态。 */
} remote_sample_t;

/** 公共接收流的连续性计数。 */
typedef struct {
  uint32_t dropped;     /**< UART 丢弃字节数。 */
  uint32_t errors;      /**< UART 错误数。 */
  uint32_t armFailures; /**< UART 接收启动失败数。 */
  uint32_t streamDrops; /**< 组件字节流丢弃数。 */
} remote_transport_t;

/** UART 任务发布、remote 任务消费的接收批次。 */
typedef struct {
  uint32_t receivedAt_ms;          /**< DMA 搬运中断的 RTOS 毫秒时间。 */
  uint16_t length;                 /**< 本批有效字节数。 */
  uint8_t data[REMOTE_BATCH_SIZE]; /**< UART 数据副本，不保证协议帧边界。 */
} remote_batch_t;

static const remote_protocol_t *activeProtocol;
static uart_t selectedPort;
static volatile remote_transport_t observed;
static volatile remote_sample_t activity;
static remote_buffer_t frameBuffer;
static uint32_t lastBatch_ms;
static bool hasBatch;

/* UART 任务为唯一生产者，remote 任务为唯一消费者；先写数据，再发布索引。 */
static remote_batch_t batches[REMOTE_BATCH_CAPACITY];
static volatile uint32_t batchHead, batchTail, streamDrops;
volatile remote_status_t remote_status = REMOTE_STATUS_WAITING;

static remote_transport_t transport(void) {
  return (remote_transport_t){
      .dropped = uart_stats[selectedPort].dropped,
      .errors = uart_stats[selectedPort].errors,
      .armFailures = uart_stats[selectedPort].rx_arm_failures,
      .streamDrops = streamDrops,
  };
}

static bool transportChanged(void) {
  remote_transport_t current = transport();
  return observed.dropped != current.dropped || observed.errors != current.errors ||
         observed.armFailures != current.armFailures || observed.streamDrops != current.streamDrops;
}

static remote_status_t currentStatus(void) {
  if (activity.status == REMOTE_STATUS_WAITING || transportChanged())
    return REMOTE_STATUS_WAITING;
  if ((uint32_t)(xTaskGetTickCount() - activity.receivedAt_ms) >= REMOTE_TIMEOUT_MS)
    return REMOTE_STATUS_TIMEOUT;
  else
    return activity.status;
}

static void process(const remote_batch_t *batch) {
  /* 传输出现丢失后清空组帧状态，重新建立连续流的基准。 */
  if (transportChanged()) {
    /* 先标记失效，再更新传输基准；高优先级读者不会接受更新中的基准。 */
    activity.status = REMOTE_STATUS_WAITING;
    frameBuffer.length = 0;
    if (activeProtocol->reset) {
      activeProtocol->reset();
    }
    observed = transport();
    /* 本批与队列中数据可能跨越传输错误，丢弃并等待新数据重新组帧。 */
    batchTail = batchHead;
    hasBatch = false;
    return;
  }
  /* 以中断采集的时间拒收排队过久的数据。 */
  if ((uint32_t)(xTaskGetTickCount() - batch->receivedAt_ms) >= REMOTE_TIMEOUT_MS) {
    activity.status = REMOTE_STATUS_TIMEOUT;
    frameBuffer.length = 0;
    if (activeProtocol->reset) {
      activeProtocol->reset();
    }
    hasBatch = false;
    return;
  }
  if (hasBatch && (uint32_t)(batch->receivedAt_ms - lastBatch_ms) >= REMOTE_TIMEOUT_MS) {
    activity.status = REMOTE_STATUS_WAITING;
    frameBuffer.length = 0;
    if (activeProtocol->reset) {
      activeProtocol->reset();
    }
  }
  lastBatch_ms = batch->receivedAt_ms;
  hasBatch = true;
  for (size_t i = 0; i < batch->length; ++i) {
    activeProtocol->receive(&frameBuffer, batch->data[i]);
  }
}

void remote_markReceived(remote_status_t status) {
  activity = (remote_sample_t){.receivedAt_ms = lastBatch_ms, .status = status};
}

static void onRx(uart_t port, const uint8_t *data, uint16_t length, uint32_t receivedAt_ms, void *context) {
  (void)port;
  (void)context;
  if (!length || length > REMOTE_BATCH_SIZE)
    debug_panic("REMOTE invalid UART batch");
  uint32_t head = batchHead;
  if ((uint32_t)(head - batchTail) == REMOTE_BATCH_CAPACITY) {
    streamDrops += length;
    return;
  }
  remote_batch_t *batch = &batches[head % REMOTE_BATCH_CAPACITY];
  memcpy(batch->data, data, length);
  batch->length = length;
  batch->receivedAt_ms = receivedAt_ms;
  batchHead = head + 1U;
}

static void remoteTask(void *argument) {
  (void)argument;
  for (;;) {
    uint32_t tail = batchTail;
    if (tail != batchHead) {
      remote_batch_t batch = batches[tail % REMOTE_BATCH_CAPACITY];
      batchTail = tail + 1U;
      process(&batch);
    }
    remote_status = currentStatus();
    vTaskDelay(REMOTE_TASK_PERIOD_MS);
  }
}

void remote_init(const remote_protocol_t *protocol, uart_t port) {
  if (activeProtocol)
    debug_panic("REMOTE invalid init");
  if ((unsigned)port >= UART_COUNT)
    debug_panic("REMOTE invalid init");
  if (!protocol)
    debug_panic("REMOTE invalid init");
  if (!protocol->receive)
    debug_panic("REMOTE invalid init");
  selectedPort = port;
  observed = transport();
  frameBuffer.length = 0;
  if (protocol->reset) {
    protocol->reset();
  }
  remote_status = REMOTE_STATUS_WAITING;
  activeProtocol = protocol;
  if (xTaskCreate(remoteTask, "remote", REMOTE_TASK_STACK_WORDS, NULL, 16, NULL) != pdPASS)
    debug_panic("REMOTE task create failed");
  uart_subscribe(port, onRx, NULL);
}

bool remote_isOnline(void) {
  if (!activeProtocol)
    debug_panic("REMOTE read before init");
  return currentStatus() == REMOTE_STATUS_ONLINE;
}
