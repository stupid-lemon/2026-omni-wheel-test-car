#include "communication/communication.h"

#include "communication_internal.h"
#include <string.h>

#include "debug/panic.h"

#define THREAD_PERIOD_MS 1U
#define IMMEDIATE_BUDGET 2U
#define PERIODIC_BUDGET 2U

static int initialized;
static communication_t *links[COMMUNICATION_LINK_CAPACITY];
static size_t linkCount;
/* 仅 communicationTx 使用，所有链路串行共享。 */
static uint8_t payload[COMMUNICATION_PAYLOAD_MAX_SIZE];

static void requireLink(const communication_t *link) {
  if (!link || !link->protocol)
    debug_panic("communication link not created");
}

static void checkCommand(const communication_t *link, uint16_t command) {
  if (command > link->protocol->commandMax)
    debug_panic("communication command");
}

static size_t publishedLinks(void) { return loadCount(&linkCount); }

static void receiveRound(void) {
  size_t count = publishedLinks();
  for (size_t i = 0; i < count; ++i) {
    links[i]->protocol->receive(links[i]);
  }
}

static void communicationRx(void *argument) {
  (void)argument;
  for (;;) {
    receiveRound();
    vTaskDelay(THREAD_PERIOD_MS);
  }
}

static int transmit(communication_t *link, uint16_t command, const void *data, size_t length) {
  int result = link->protocol->send(link, command, data, length);
  countStat(result == 0 ? &link->stats.txQueued : &link->stats.txRejected);
  return result;
}

static void sendImmediate(communication_t *link) {
  for (size_t budget = 0; budget < IMMEDIATE_BUDGET; ++budget) {
    uint32_t tail = loadIndex(&link->sendTail);
    int available = tail != loadIndex(&link->sendHead);
    if (!available)
      break;
    size_t index = tail % COMMUNICATION_SEND_CAPACITY;
    /* 队头在成功出队前不变，生产者不能覆盖占用槽。 */
    if (transmit(link, link->sends[index].command, link->sends[index].data, link->sends[index].length) != 0)
      break;
    storeIndex(&link->sendTail, tail + 1U);
  }
}

static void sendPeriodic(communication_t *link) {
  uint32_t now_ms = xTaskGetTickCount();
  size_t count = loadCount(&link->txCount);
  for (size_t i = 0; i < count; ++i) {
    if ((uint32_t)(now_ms - link->tx[i].lastCycleMs) < link->tx[i].config.periodMs)
      continue;
    link->tx[i].lastCycleMs = now_ms;
    link->tx[i].pending = 1;
  }
  size_t budget = PERIODIC_BUDGET;
  for (size_t visited = 0; visited < count && budget; ++visited) {
    size_t i = link->txCursor;
    link->txCursor = (i + 1U) % count;
    if (!link->tx[i].pending)
      continue;
    --budget;
    size_t capacity = link->protocol->payloadCapacity;
    memset(payload, 0, capacity);
    size_t length = link->tx[i].config.callback(payload, capacity, link->tx[i].config.context);
    if (length > capacity)
      debug_panic("communication Tx length");
    if (!length) {
      countStat(&link->stats.txSkipped);
      link->tx[i].pending = 0;
    } else if (transmit(link, link->tx[i].command, payload, length) == 0) {
      link->tx[i].pending = 0;
    } else
      break;
  }
}

static void transmitRound(void) {
  size_t count = publishedLinks();
  for (size_t i = 0; i < count; ++i) {
    sendImmediate(links[i]);
    sendPeriodic(links[i]);
  }
}

static void communicationTx(void *argument) {
  (void)argument;
  for (;;) {
    transmitRound();
    vTaskDelay(THREAD_PERIOD_MS);
  }
}

void communication_init(void) {
  if (initialized)
    debug_panic("communication already initialized");
  if (xTaskCreate(communicationRx, "communicationRx", 384U, NULL, 16, NULL) != pdPASS ||
      xTaskCreate(communicationTx, "communicationTx", 384U, NULL, 16, NULL) != pdPASS)
    debug_panic("communication task create failed");
  initialized = 1;
}

void communication_create(communication_t *link, const communication_protocol_t *protocol,
                          const communication_config_t *config) {
  if (!initialized || !link)
    debug_panic("communication create arguments");
  if (link->protocol || !config || linkCount == COMMUNICATION_LINK_CAPACITY)
    debug_panic("communication create arguments");
  if (!protocol)
    debug_panic("communication create arguments");
  if (!protocol->create || !protocol->receive || !protocol->send)
    debug_panic("communication create arguments");
  link->config = *config;
  size_t capacity = protocol->payloadCapacity;
  if (!capacity || capacity > COMMUNICATION_PAYLOAD_MAX_SIZE)
    debug_panic("communication payload capacity");
  protocol->create(link);
  /* 传输回调可先于订阅返回，协议指针随完整链路一起发布。 */
  link->protocol = protocol;
  size_t index = loadCount(&linkCount);
  links[index] = link;
  storeCount(&linkCount, index + 1U);
}

const watchdog_t *communication_monitorRx(communication_t *link, uint32_t command, uint32_t timeout_ms) {
  requireLink(link);
  if (link->rxWatchdog || (command != COMMUNICATION_ANY_RX_COMMAND && command > link->protocol->commandMax))
    debug_panic("communication Rx monitor configuration");
  vTaskSuspendAll();
  link->monitoredRxCommand = command;
  link->rxWatchdog = watchdog_register(timeout_ms);
  (void)xTaskResumeAll();
  return link->rxWatchdog;
}

static int overlaps(const void *left, size_t leftSize, const void *right, size_t rightSize) {
  if (!left || !right)
    return 0;
  if (!leftSize || !rightSize)
    return 0;
  uintptr_t a = (uintptr_t)left, b = (uintptr_t)right;
  return a <= b ? b - a < leftSize : a - b < rightSize;
}

void communication_register(communication_t *link, const communication_register_config_t *config) {
  requireLink(link);
  if (!config)
    debug_panic("communication registration");
  checkCommand(link, config->command);
  if (config->direction == COMMUNICATION_RX) {
    const communication_rx_config_t *rx = &config->rx;
    if (!rx->storage && !rx->callback)
      debug_panic("communication Rx registration");
    if (rx->minLength > rx->maxLength)
      debug_panic("communication Rx registration");
    if (rx->maxLength > link->protocol->payloadCapacity)
      debug_panic("communication Rx registration");
    if (link->rxCount == COMMUNICATION_RX_CAPACITY)
      debug_panic("communication Rx registration");
    if (link->protocol->validateRx) {
      link->protocol->validateRx(link, config->command);
    }
    for (size_t l = 0; l < linkCount; ++l) {
      communication_t *other = links[l];
      for (size_t i = 0; i < other->rxCount; ++i) {
        if ((other == link && other->rx[i].command == config->command) ||
            overlaps(rx->storage, rx->maxLength, other->rx[i].config.storage, other->rx[i].config.maxLength))
          debug_panic("communication duplicate Rx");
      }
    }
    if (rx->storage) {
      memset(rx->storage, 0, rx->maxLength);
    }
    size_t i = link->rxCount;
    link->rx[i].command = config->command;
    link->rx[i].config = *rx;
    storeCount(&link->rxCount, i + 1U);
  } else if (config->direction == COMMUNICATION_TX) {
    const communication_tx_config_t *tx = &config->tx;
    if (!tx->callback)
      debug_panic("communication Tx registration");
    if (!tx->periodMs)
      debug_panic("communication Tx registration");
    if (tx->periodMs > INT32_MAX)
      debug_panic("communication Tx registration");
    if (link->txCount == COMMUNICATION_TX_CAPACITY)
      debug_panic("communication Tx registration");
    /* 同一链路上的发送命令必须唯一。 */
    for (size_t i = 0; i < link->txCount; ++i) {
      if (link->tx[i].command == config->command)
        debug_panic("communication duplicate Tx");
    }
    size_t i = link->txCount;
    link->tx[i].command = config->command;
    link->tx[i].config = *tx;
    link->tx[i].lastCycleMs = xTaskGetTickCount();
    storeCount(&link->txCount, i + 1U);
  } else
    debug_panic("communication direction");
}

void communication_deliver(communication_t *link, const communication_message_t *message) {
  countStat(&link->stats.rxFrames);
  size_t count = loadCount(&link->rxCount);
  for (size_t i = 0; i < count; ++i) {
    if (link->rx[i].command != message->command)
      continue;
    const communication_rx_config_t *rx = &link->rx[i].config;
    if (message->length < rx->minLength || message->length > rx->maxLength) {
      countStat(&link->stats.rxRejected);
      return;
    }
    communication_message_t view = *message;
    vTaskSuspendAll();
    if (rx->storage) {
      if (message->length) {
        memcpy(rx->storage, message->data, message->length);
      }
      if (message->length < rx->maxLength) {
        memset((uint8_t *)rx->storage + message->length, 0, rx->maxLength - message->length);
      }
      view.data = rx->storage;
    }
    if (link->rxWatchdog &&
        (link->monitoredRxCommand == COMMUNICATION_ANY_RX_COMMAND || link->monitoredRxCommand == message->command))
      watchdog_feed(link->rxWatchdog, message->receivedAtMs);
    (void)xTaskResumeAll();
    countStat(&link->stats.rxDelivered);
    if (rx->callback) {
      rx->callback(&view, rx->context);
    }
    return;
  }
  countStat(&link->stats.rxUnknown);
}

int communication_send(communication_t *link, uint16_t command, const void *data, size_t length) {
  requireLink(link);
  checkCommand(link, command);
  if ((!data && length) || length > link->protocol->payloadCapacity)
    debug_panic("communication send arguments");
  vTaskSuspendAll();
  uint32_t head = loadIndex(&link->sendHead);
  if ((uint32_t)(head - loadIndex(&link->sendTail)) == COMMUNICATION_SEND_CAPACITY) {
    countStat(&link->stats.txRejected);
    (void)xTaskResumeAll();
    return -1;
  }
  size_t i = head % COMMUNICATION_SEND_CAPACITY;
  link->sends[i].command = command;
  link->sends[i].length = length;
  if (length) {
    memcpy(link->sends[i].data, data, length);
  }
  storeIndex(&link->sendHead, head + 1U);
  countStat(&link->stats.txAccepted);
  (void)xTaskResumeAll();
  return 0;
}

size_t communication_getPayloadCapacity(const communication_t *link) {
  requireLink(link);
  return link->protocol->payloadCapacity;
}

void communication_getStats(const communication_t *link, communication_stats_t *output) {
  requireLink(link);
  if (!output)
    debug_panic("communication stats output");
  *output = (communication_stats_t){
      .rxFrames = __atomic_load_n(&link->stats.rxFrames, __ATOMIC_RELAXED),
      .rxDelivered = __atomic_load_n(&link->stats.rxDelivered, __ATOMIC_RELAXED),
      .rxUnknown = __atomic_load_n(&link->stats.rxUnknown, __ATOMIC_RELAXED),
      .rxRejected = __atomic_load_n(&link->stats.rxRejected, __ATOMIC_RELAXED),
      .rxDropped = __atomic_load_n(&link->rawDropped, __ATOMIC_RELAXED),
      .rxHeaderErrors = __atomic_load_n(&link->stats.rxHeaderErrors, __ATOMIC_RELAXED),
      .rxLengthErrors = __atomic_load_n(&link->stats.rxLengthErrors, __ATOMIC_RELAXED),
      .rxCrcErrors = __atomic_load_n(&link->stats.rxCrcErrors, __ATOMIC_RELAXED),
      .rxResets = __atomic_load_n(&link->stats.rxResets, __ATOMIC_RELAXED),
      .txAccepted = __atomic_load_n(&link->stats.txAccepted, __ATOMIC_RELAXED),
      .txQueued = __atomic_load_n(&link->stats.txQueued, __ATOMIC_RELAXED),
      .txRejected = __atomic_load_n(&link->stats.txRejected, __ATOMIC_RELAXED),
      .txSkipped = __atomic_load_n(&link->stats.txSkipped, __ATOMIC_RELAXED),
  };
}
