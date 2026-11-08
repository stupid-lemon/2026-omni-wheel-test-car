/**
 * @file bsp/can.h
 * @brief CAN 帧订阅与异步收发。
 */

#ifndef RMCB_CAN_H_
#define RMCB_CAN_H_

/**
 * @note 任务上下文，由调用方保证；契约违例调用 panic，可恢复错误计数并返回失败。
 */

#include <stdint.h>

/** 扩展帧标志：帧 ID 置此位表示 29 位扩展帧（SocketCAN 惯例） */
#define CAN_EFF_FLAG 0x80000000U
/** 29 位扩展 ID 掩码 */
#define CAN_EFF_MASK 0x1FFFFFFFU
/** 11 位标准 ID 掩码 */
#define CAN_SFF_MASK 0x7FFU

/** 合成扩展帧 ID：取 29 位值域并置 EFF 标志位（值域外的位被丢弃） */
#define CAN_EFF_ID(id) (((uint32_t)(id) & CAN_EFF_MASK) | CAN_EFF_FLAG)
/** 合成标准帧 ID：取 11 位值域（值域外的位被丢弃） */
#define CAN_SFF_ID(id) ((uint32_t)(id) & CAN_SFF_MASK)

/** CAN 总线 */
typedef enum {
  CAN_1, /**< CAN1，1 Mbps */
  CAN_2, /**< CAN2，1 Mbps */
  CAN_COUNT,
} can_t;

/** CAN 数据帧 */
typedef struct {
  uint32_t id;     /**< 帧 ID：标准帧 0..CAN_SFF_MASK；扩展帧 CAN_EFF_FLAG | (0..CAN_EFF_MASK) */
  uint8_t length;  /**< 数据长度，0..8 */
  uint8_t data[8]; /**< 数据 */
} can_frame_t;

/**
 * @brief 订阅回调函数原型
 * @note 在 High 优先级 CAN Rx 任务上下文执行，须短小、不得阻塞或延时。
 *       receivedAtMs 为 ISR 搬运时的 RTOS 启动毫秒数。
 *       frame 仅在回调期间有效；需要保留时由调用方复制，见 subscribe。
 */
typedef void (*can_callback_t)(can_t bus, const can_frame_t *frame, uint32_t receivedAtMs, void *context);

/** 调试器可直读的统计（volatile 全局单例） */
typedef struct {
  uint32_t received;       /**< 已分发帧数 */
  uint32_t transmitted;    /**< 已提交硬件的帧数（不代表已获总线 ACK） */
  uint32_t rx_lost;        /**< 接收队列满或硬件 FIFO 溢出丢弃 */
  uint32_t rx_lost_at_ms;  /**< 最近一次接收丢帧时刻；rx_lost 非零时有意义。 */
  uint32_t tx_dropped;     /**< 丢弃帧数：总线未运行、队列满或硬件提交失败 */
  uint32_t errors;         /**< HAL/API 错误与错误回调事件计数 */
  uint32_t hal_error_code; /**< HAL CAN ErrorCode 位累积 OR（含 bxCAN 错误标志） */
} can_stats_t;

/** 通信任务与中断路径更新；调试器直接查看 */
extern volatile can_stats_t can_stats[CAN_COUNT];

/**
 * @brief 订阅帧（ID/mask 匹配，标准 / 扩展统一编码）
 * @param[in] bus 总线
 * @param[in] id 匹配基准 ID（规范形式，见 can_frame_t.id）；**帧类型由它决定**
 * @param[in] mask 必须非零。关心的 ID 数值位为 1（不含帧类型位）；(frame.id ^ id) & mask == 0 即匹配
 * @param[in] callback 回调，必须非空
 * @param[in] context 回调上下文，原样透传
 * @note 参数非法或订阅预算满时停机
 * @note 每路最多 8 条，无注销；context 在订阅期间有效，回调可能先于注册返回。
 *       重叠掩码分发给全部匹配回调。任意时刻可注册，任务随后同步过滤器。
 *       id 的 EFF 位决定标准/扩展帧，mask 仅含对应的 11/29 位数值位。
 *       例：id=CAN_SFF_ID(0x200)、mask=0x7F0 匹配 0x200–0x20F。
 *       过滤器 CAN1 用 bank 0–7，CAN2 用 8–15，SlaveStartFilterBank=8，每订阅一组。
 */
void can_subscribe(can_t bus, uint32_t id, uint32_t mask, can_callback_t callback, void *context);

/**
 * @brief 发送数据帧（入队，非阻塞）
 * @param[in] bus 总线
 * @param[in] frame 数据帧，非空。id 非规范形式或 length > 8 时停机。
 * @return 0 已入队；-1 队列满或总线未运行
 * @note Tx 任务优先级为 33，高于 controller/motor 的 32，独占总线启停、过滤器同步和硬件发送。
 *       提交成功通知 Tx；硬件邮箱和总线维护最多每 1 ms 重查，调度延迟另计。
 *       任务自动启用总线，失败每 100 ms 重试，启动窗口内提交返回 -1。
 *       启停超时进入 HAL ERROR 后重初始化本路并恢复过滤器；恢复期间拒绝新提交。
 *       bus-off 重启后保留监听态，等待硬件 BOFF 清除才接受提交；等待 100 ms 未恢复则停止并重试。
 *       每路队列深 16，入队复制帧，返回后可复用原缓冲；成功入队不代表已发送，队满计数。
 */
int can_send(can_t bus, const can_frame_t *frame);

/** 预留一个最新帧发送槽；每路最多 8 个，无注销，须在该 ID 首次发送前调用。
 * 独占此 ID，随后禁止使用普通 send 发送它。只预留存储，不发送。
 * @param[in] bus 总线。
 * @param[in] id 规范的标准或扩展 ID。
 */
void can_reserveLatest(can_t bus, uint32_t id);

/** 替换该 ID 尚未交给硬件的帧；截止时刻使用 RTOS 启动毫秒数。
 * @param[in] bus 总线。
 * @param[in] frame 非空、已 reserveLatest 的帧。
 * @param[in] expiresAtMs 截止时刻，未来距离须小于 2^31 ms；到期即丢弃。
 * @return 0 接受；-1 总线离线或已到期，此时也撤销旧待发帧。
 * @note 不续期、不重复发送，不能撤回硬件邮箱中的帧；bus-off 时清除全部最新帧槽。
 */
int can_sendLatest(can_t bus, const can_frame_t *frame, uint32_t expiresAtMs);

/** 撤销该 ID 尚未交给硬件的帧。
 * @param[in] bus 总线。
 * @param[in] id 已预留的 ID。
 */
void can_cancelLatest(can_t bus, uint32_t id);

/** 登记标准 CAN 设备地址占用，无注销；每路最多 8 个端点。
 * 在订阅及首次发送前调用。检查反馈 ID 重复、命令掩码重叠和收发交叉占用。
 * 相同 owner、命令 ID 和掩码可共享命令地址；反馈 ID 仍必须唯一。
 * 不订阅、不分配发送槽、不调度设备。未登记的外部设备仍需调用方统一规划。
 * @param[in] bus 总线。
 * @param[in] feedbackId 设备发送的标准帧 ID。
 * @param[in] commandId 主机发送的标准帧 ID。
 * @param[in] commandMask 设备接收地址的非零 11 位掩码。
 * @param[in] owner 非空、持续有效的命令地址所有者身份，仅作身份比较。
 */
void can_claimEndpoint(can_t bus, uint16_t feedbackId, uint16_t commandId, uint16_t commandMask, const void *owner);

#endif /* RMCB_CAN_H_ */
