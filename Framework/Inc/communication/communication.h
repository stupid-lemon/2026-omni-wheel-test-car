/**
 * @file communication/communication.h
 * @brief CAN/UART 统一消息接收与定时发送。
 * @details
 * 同一初始化任务按 init、create、register 串行调用。链路为零初始化 static
 * 对象，创建后禁止复制、移动或改字段，无注销/协议切换。 create
 * 建立硬件订阅，登记发布后立即生效，登记前消息按未知消息处理。 communicationRx/Tx 为 below-normal 线程，每轮延时 1
 * ms，各自于调度锁外执行 Rx/Tx 回调；回调不阻塞、延时或 init/create/register，可 send。 组件维护 Rx
 * 存储，其他任务须用短时调度锁包围完整读取，禁止 ISR；回调间共享业务状态由调用方同步，volatile 不保证跨字段一致性。
 * UART 时间为 DMA 搬运中断时间，CAN 为 ISR 接收时间，均为 uint32_t RTOS 毫秒；相邻周期观察和 UART
 * 非空批次间隔须小于完整回绕周期。 线上格式错误、Rx 溢出、Tx 拒收只计数；非法参数、重复登记、预算耗尽调用 debug_panic。
 */
#ifndef RMCB_COMMUNICATION_H_
#define RMCB_COMMUNICATION_H_

#include "bsp/can.h"
#include "bsp/uart.h"
#include "core/watchdog.h"
#include <stddef.h>
#include <stdint.h>

/** 全局链路预算。 */
#define COMMUNICATION_LINK_CAPACITY 4U
/** 监测链路上所有成功交付的接收命令。 */
#define COMMUNICATION_ANY_RX_COMMAND UINT32_MAX
/** 每链路接收登记预算。 */
#define COMMUNICATION_RX_CAPACITY 60U
/** 每链路周期发送登记预算。 */
#define COMMUNICATION_TX_CAPACITY 30U
/** 每链路即时发送队列深度。 */
#define COMMUNICATION_SEND_CAPACITY 4U
/** 最大载荷字节数。 */
#define COMMUNICATION_PAYLOAD_MAX_SIZE 300U
/** 最大 UART 帧字节数。 */
#define COMMUNICATION_FRAME_MAX_SIZE 309U
/** 每链路 CAN 接收队列深度。 */
#define COMMUNICATION_CAN_RX_CAPACITY 32U
/** 每链路 UART 接收字节容量。 */
#define COMMUNICATION_UART_RX_CAPACITY 1024U
/** 每链路 UART 批次描述符容量。 */
#define COMMUNICATION_UART_BATCH_CAPACITY 32U

/** 调用方持有的链路对象。 */
typedef struct communication communication_t;

/** CAN 接收范围；发送命令可在范围之外，地址规划遵循 CAN 传输接口契约。 */
typedef struct {
  can_t bus;            /**< 总线。 */
  uint16_t receiveId;   /**< 标准 ID 基准。 */
  uint16_t receiveMask; /**< 非零 11 位掩码。 */
} communication_can_config_t;
/** UART 配置，硬件通信参数由调用方配置，帧头由所选协议固定。 */
typedef struct {
  uart_t port;    /**< UART1 或 UART2，独占订阅。 */
  uint32_t gapMs; /**< 残帧批次间隔，1..INT32_MAX 毫秒。 */
} communication_uart_config_t;
/** 由协议虚表决定有效成员，create 复制配置。 */
typedef union {
  communication_can_config_t can;   /**< board 使用 CAN 配置。 */
  communication_uart_config_t uart; /**< computer/referee 使用 UART 配置。 */
} communication_config_t;

/** 通信协议实现契约。create/校验入口由初始化任务调用，receive/send 各自由 Rx/Tx 线程调用。
 * 所有入口均在调度锁外执行，不得阻塞、重入或改变登记；虚表生命周期覆盖链路使用期。
 */
typedef struct communication_protocol {
  size_t payloadCapacity;                                            /**< 本链路载荷容量。 */
  uint16_t commandMax;                                               /**< 命令上限。 */
  void (*create)(communication_t *link);                             /**< 检查协议配置并建立传输订阅。 */
  void (*validateRx)(const communication_t *link, uint16_t command); /**< 可选的接收登记范围检查。 */
  void (*receive)(communication_t *link);                            /**< 有界消费原始输入并交付消息。 */
  int (*send)(communication_t *link, uint16_t command, const void *data, size_t length); /**< 编码并提交 传输层。 */
} communication_protocol_t;

/** 回调只读视图，结构及 data 指针仅在本次回调有效，不得保存。 */
typedef struct {
  uint16_t command;      /**< CAN 标准 ID 或 UART 命令。 */
  const void *data;      /**< 登记存储或不保证对齐的临时载荷。 */
  size_t length;         /**< 实际载荷字节数。 */
  uint32_t receivedAtMs; /**< 接收时间，毫秒。 */
} communication_message_t;

/** @param message 已通过登记长度检查且存储已更新的消息。
 * @param context 登记上下文，回调约束见文件契约。
 */
typedef void (*communication_rx_callback_t)(const communication_message_t *message, void *context);
/** @param output 本次有效、已清零的载荷缓冲，不得保存。
 * @param capacity 当前传输载荷容量，CAN 为 8，UART 为 300。
 * @param context 登记上下文，回调约束见文件契约。
 * @return 实际载荷长度；0 跳过，超过 capacity 属于契约违例。
 */
typedef size_t (*communication_tx_callback_t)(uint8_t *output, size_t capacity, void *context);

/** 接收登记；storage 和 callback 至少提供一个，存储不得与任何 Rx 登记重叠。 */
typedef struct {
  size_t minLength;                     /**< 最小长度。 */
  size_t maxLength;                     /**< 最大长度，且为 storage 所需容量。 */
  void *storage;                        /**< 可为 NULL，组件独占写，登记时清零。 */
  communication_rx_callback_t callback; /**< 可为 NULL，锁外通知。 */
  void *context;                        /**< 持续有效的上下文。 */
} communication_rx_config_t;
/** 周期发送登记，延迟周期合并，失败保留待发状态并重新生成最新载荷。 */
typedef struct {
  uint32_t periodMs;                    /**< 周期，1..INT32_MAX 毫秒，从登记生效起算。 */
  communication_tx_callback_t callback; /**< 非 NULL 的载荷生成函数。 */
  void *context;                        /**< 持续有效的上下文。 */
} communication_tx_config_t;
/** 登记方向。 */
typedef enum {
  COMMUNICATION_RX, /**< 接收登记。 */
  COMMUNICATION_TX, /**< 定时发送登记。 */
} communication_direction_t;
/** 同一链路、同一方向命令独占；同命令可同时登记 Rx 和 Tx。 */
typedef struct {
  uint16_t command;                    /**< 消息命令。 */
  communication_direction_t direction; /**< 有效联合成员。 */
  union {
    communication_rx_config_t rx; /**< 接收配置。 */
    communication_tx_config_t tx; /**< 定时发送配置。 */
  };
} communication_register_config_t;

/** 诊断计数自然回绕；传输层 入队成功不代表硬件发送或对端收到。 */
typedef struct {
  uint32_t rxFrames;       /**< 通过传输检查的帧数。 */
  uint32_t rxDelivered;    /**< 已登记且长度合法的消息数。 */
  uint32_t rxUnknown;      /**< 未登记命令数。 */
  uint32_t rxRejected;     /**< 已登记消息长度错误数。 */
  uint32_t rxDropped;      /**< 原始输入丢弃：CAN 溢出帧数，UART 溢出或错误批次字节数。 */
  uint32_t rxHeaderErrors; /**< UART 候选头 CRC8 错误。 */
  uint32_t rxLengthErrors; /**< UART 候选头超长。 */
  uint32_t rxCrcErrors;    /**< UART 整帧 CRC16 错误。 */
  uint32_t rxResets;       /**< UART 连续性或间隔复位次数，不清空业务存储。 */
  uint32_t txAccepted;     /**< 即时请求进入组件队列次数。 */
  uint32_t txQueued;       /**< 即时或周期帧进入 传输层 队列次数。 */
  uint32_t txRejected;     /**< 即时队满或 传输层 拒收尝试次数。 */
  uint32_t txSkipped;      /**< 周期回调返回零次数。 */
} communication_stats_t;

/** 完整静态存储，字段仅由组件维护。 */
struct communication {
  /** @cond COMMUNICATION_STORAGE */
  const communication_protocol_t *protocol;
  communication_config_t config;
  watchdog_t *rxWatchdog;
  uint32_t monitoredRxCommand;
  struct {
    uint16_t command;
    communication_rx_config_t config;
  } rx[COMMUNICATION_RX_CAPACITY];
  size_t rxCount;
  struct {
    uint16_t command;
    communication_tx_config_t config;
    uint32_t lastCycleMs;
    unsigned char pending;
  } tx[COMMUNICATION_TX_CAPACITY];
  size_t txCount, txCursor;
  struct {
    uint16_t command;
    size_t length;
    uint8_t data[COMMUNICATION_PAYLOAD_MAX_SIZE];
  } sends[COMMUNICATION_SEND_CAPACITY];
  uint32_t sendHead, sendTail;
  union {
    struct {
      struct {
        can_frame_t frame;
        uint32_t receivedAtMs;
      } frames[COMMUNICATION_CAN_RX_CAPACITY];
      uint32_t head, tail;
    } can;
    struct {
      uint8_t bytes[COMMUNICATION_UART_RX_CAPACITY];
      struct {
        uint32_t begin, end, receivedAtMs, generation;
      } batches[COMMUNICATION_UART_BATCH_CAPACITY];
      uint32_t head, tail, batchHead, batchTail;
      uint32_t generation, parseGeneration;
      uint32_t dropped, errors, armFailures;
      uint8_t buffer[COMMUNICATION_FRAME_MAX_SIZE];
      size_t buffered;
      uint32_t lastBatchMs;
      unsigned char hasBatch;
      uint8_t sof;
      uint8_t sequence;
    } uart;
  } input;
  uint32_t rawDropped;
  communication_stats_t stats;
  /** @endcond */
};

/** 初始化单实例服务一次；两线程栈各 384 个 32 位字。 */
void communication_init(void);
/** 建立链路并启动硬件订阅，创建前须 init，返回前可能收到原始数据。
 * @param link 非 NULL、零初始化且持续有效的静态对象。
 * @param protocol computer、board 或 referee 的静态协议虚表。
 * @param config 非 NULL，复制协议对应配置。
 */
void communication_create(communication_t *link, const communication_protocol_t *protocol,
                          const communication_config_t *config);
/** 在 create 后由初始化任务调用一次，监测指定接收命令或 COMMUNICATION_ANY_RX_COMMAND。
 * timeout_ms 按报文周期设置，范围为 1..INT32_MAX。仅通过登记长度检查的报文按接收时刻续期。
 * 返回持续有效的只读状态，首次有效接收前为离线。读取消息存储与状态的一致快照须持调度锁。
 */
const watchdog_t *communication_monitorRx(communication_t *link, uint32_t command, uint32_t timeout_ms);
/** 追加并发布完整登记项，返回前可能执行回调，不支持替换或注销。
 * @param link 已 create 的链路。
 * @param config 非 NULL，复制配置；context 和 storage 的生命周期覆盖链路使用期。
 */
void communication_register(communication_t *link, const communication_register_config_t *config);
/** 异步提交即时消息，Tx 线程按链路 FIFO 重试，周期发送独立轮转；不提供交付期限。
 * @param link 已 create 的链路。
 * @param command CAN 标准 ID 或 UART 命令。
 * @param data 只在 length 为零时允许 NULL；调用时数据稳定且不与链路存储重叠。
 * @param length 不超过当前协议载荷容量。
 * @return 0 已复制入组件队列，-1 队满；不表示 传输层 已接受或硬件已发送。
 */
int communication_send(communication_t *link, uint16_t command, const void *data, size_t length);
/** @param link 已 create 的链路。
 * @return CAN 为 8，UART 为 300。
 */
size_t communication_getPayloadCapacity(const communication_t *link);
/** @param link 已 create 的链路。
 * @param output 非 NULL，逐字段原子读取的统计；字段可能来自相邻时刻，不保证整组一致。
 */
void communication_getStats(const communication_t *link, communication_stats_t *output);

#endif /* RMCB_COMMUNICATION_H_ */
