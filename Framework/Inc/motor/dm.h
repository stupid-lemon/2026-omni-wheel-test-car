/**
 * @file motor/dm.h
 * @brief DM-J3507-2EC 传统 CAN 三模式控制。
 * @details 先 motor_dm_init，再登记零初始化且持续有效的对象；允许运行期追加，无注销、销毁或模式切换。
 * 登记后不得复制、移动或改字段。业务接口由同一 RTOS 控制任务串行调用，禁止 ISR。
 * CAN 任务直接解析、发布测量与累计位置，无组件原始帧队列，read 不推进解析。
 * 回调与业务用短时调度锁保护一致性，不屏蔽 ISR、不阻塞或等待外设。独立 dmMotor 线程推进核对、管理和运动发送，
 * 由 motor_dm_init 创建；不保证跨电机原子更新。
 *
 * ## 协议与配置
 * 传统 1 Mbps 标准 CAN，电调须预设模式；不实现 CAN FD、参数写入、保存零位或力位混合模式。
 * 登记后自动读取 CTRL_MODE、PMAX、VMAX、TMAX 与配置核对，不写回或切换设备配置。
 * 参数使用总线保留 ID 0x7FF，禁止外部设备/其他客户端占用或并发访问；每寄存器 20 ms 重试，整轮 500 ms 超时。
 * 模式按编码 1/2/3 核对，PMAX/VMAX 回复由 rad、rad/s 转为 deg、deg/s 后与配置 float 精确比较，TMAX 不换算。
 * PMAX/VMAX 配置使用寄存器 float 值乘 57.295779513082320877f，不截断显示值。
 * 核对失败/超时禁止使能和运动，修正配置或连接后显式 reset 重核对。
 * 核对期间不发布运动测量；首次核对后收到满足复位条件的反馈自动 reset，失联后重新核对，不恢复在线或旧目标。
 * 每次从 IDLE 请求使能清除旧基准并重新核对，通过后才发送使能；重复请求不重启核对。
 * 从在线状态请求使能时，确认后自动 reset 重建基准；停用请求、超时或故障取消该自动复位，故障后仍须显式 reset。
 * 反馈已含产品减速器，不再除以 7；位置/速度/力矩单位 deg、deg/s、N·m。
 * 位置 = direction × (原生位置 − zeroPosition)，命令逆变换；额外传动由上层处理，不写设备零位。
 * deviceId、feedbackId 范围见配置字段；命令按低 8 位匹配，登记拒绝高位不同但低字节相同的冲突，其他设备仍须整车规划。
 * 每设备占一个端点、精确订阅和最新帧槽，每路 CAN 预算各 8，受其他组件占用限制。
 * 所有模式均用 PMAX/VMAX/TMAX 解码反馈，须与电调一致，使用限幅不改变编码量程。
 * velocityLimit 始终使用；positionMin/Max 仅用于 MIT/位置速度模式，方向和零位变换后须在协议范围内。
 * 其他限幅仅用于 MIT，未用字段可置零；Kp/Kd 单位 N·m/deg、N·m·s/deg，允许零。
 * Kp/Kd 上限分别为 500×pi/180、5×pi/180；线缆协议仍使用 rad、rad/s 和原始增益范围，驱动内部换算。
 * torqueFeedforwardLimit 不限制 Kp/Kd 产生的总力矩；拒绝与设备管理字节串冲突的极值命令。
 *
 * ## 反馈与恢复
 * position 不承诺连续多圈；累计位移按原始编码差分，不受软件零位影响，不按周期展开 PMAX 边界。
 * 不检查位移跳变，不能识别反馈间设备重启或位置重置；调用方保证原始位置连续。
 * 接收时间为 ISR 搬运的 RTOS 毫秒，非设备采样时间；超时宏范围 (0, 2^31) ms。
 * CAN 队列/FIFO 丢帧使同总线尚未越过丢帧时刻的测量保守失效。
 * 丢帧、非法反馈、超时或设备故障锁定离线、撤销目标；后续反馈不自动恢复。
 * 反馈看门狗跟踪合法反馈时效，online 表示测量整体在线；离线读取失败保留输出，设备状态仍更新以处理管理请求。
 * reset 要求合法、新鲜、无故障且晚于最近有效丢帧时刻的反馈，同毫秒拒绝；不等新帧、不清 CAN 队列、不写设备零位。
 * 成功后累计位移为零，不自动使能；具体状态条件见 motor_dm_reset。
 *
 * ## 请求与目标
 * 核对通过后可先使能以获得反馈；首次有效反馈自动 reset；在线状态发起使能会在确认后自动重建基准，故障离线恢复须显式 reset 再提交目标。使能确认须晚于本次请求首次成功入队，重复请求不续期。
 * 使能/清故障超时转停用，每 20 ms 重试到新反馈确认；管理命令使用所选模式 CAN ID。
 * READY 不发运动目标、不设首个目标期限，成功 submit 后 ACTIVE 才周期发送。
 * 反馈超时、退出使能或故障撤销目标并请求停用，由 dmMotor 线程重试；重连、清故障、使能不解除测量离线或恢复旧目标。
 * stop 不发送全零位置目标。目标持续到替换、停止或故障，不按提交时间过期；状态不允许或超限返回 -1，保留旧目标。
 * 调用方保证配置和命令所用浮点值有限，编解码及坐标换算可表示、非零比例不下溢；模块不检查有限性。
 * 非法对象、模式/范围配置、重复登记或预算耗尽调用 debug_panic，不静默裁剪目标。
 * 提交/停止撤销对应待发帧，运动帧截止取反馈期限与本次处理后 20 ms 的较早值。
 * 普通 FIFO 禁写预留 ID；bus-off 清除最新待发帧，硬件邮箱帧不保证撤回。
 * submit 成功非总线 ACK 或设备执行；控制任务停止时发送线程仍保持旧目标，目标新鲜度、设备超时及系统故障处理须独立配置。
 *
 * ## 协议依据
 * [DM-J3507-2EC 官方手册](https://github.com/dmBots/DM-J3507-2EC/tree/master/manual)，User Manual V1.1 传统 CAN 协议。
 */
#ifndef RMCB_MOTOR_DM_H_
#define RMCB_MOTOR_DM_H_

#include "bsp/can.h"
#include "core/watchdog.h"
#include <stdint.h>

/** 本驱动全部电机的反馈超时，单位 ms。 */
#define MOTOR_DM_FEEDBACK_TIMEOUT_MS 100U
/** 使能和清故障请求的确认超时，单位 ms。 */
#define MOTOR_DM_REQUEST_TIMEOUT_MS 500U

/** 登记后固定的控制模式；组件不写电调模式寄存器。 */
typedef enum {
  MOTOR_DM_MODE_MIT,               /**< MIT 五参数。 */
  MOTOR_DM_MODE_POSITION_VELOCITY, /**< 位置和速度上限。 */
  MOTOR_DM_MODE_VELOCITY,          /**< 有符号速度。 */
} motor_dm_mode_t;

/** DM3507 配置，输出轴已包含产品减速器，不再除以 7。 */
typedef struct {
  can_t bus;           /**< CAN 总线。 */
  int8_t direction;    /**< +1 或 -1。 */
  float zeroPosition;  /**< 软件零位，产品输出轴原生坐标 deg。 */
  uint16_t deviceId;   /**< 限定 1..15，匹配反馈内的 4 位 ID。 */
  uint16_t feedbackId; /**< 唯一 Master ID，0..0x7fe，不能形成回显地址冲突。 */
  motor_dm_mode_t mode;         /**< 须与电调当前模式一致。 */
  float protocolPositionMax;    /**< 电调 PMAX 换算为 deg，正数；所有模式均用于反馈解码。 */
  float protocolVelocityMax;    /**< 电调 VMAX 换算为 deg/s，正数。 */
  float protocolTorqueMax;      /**< 电调 TMAX，正数，N·m。 */
  float positionMin;            /**< MIT/位置速度模式的位置下限，deg。 */
  float positionMax;            /**< MIT/位置速度模式的位置上限，deg。 */
  float velocityLimit;          /**< 所有模式的速度绝对值上限，正数且不超过 VMAX，deg/s。 */
  float torqueFeedforwardLimit; /**< MIT 前馈绝对值上限，N·m。 */
  float kpLimit;                /**< MIT 最大刚度，N·m/deg，0..500×pi/180。 */
  float kdLimit;                /**< MIT 最大阻尼，N·m·s/deg，0..5×pi/180。 */
} motor_dm_config_t;

/** 控制命令；使用登记配置的模式，不切换设备模式。
 * MIT 使用 position/velocity/torqueFeedforward/kp/kd；位置速度使用 position/velocityLimit；
 * 速度模式只使用 velocity。未使用字段忽略，可置零。
 */
typedef struct {
  float position;          /**< deg。 */
  float velocity;          /**< 有符号 deg/s。 */
  float torqueFeedforward; /**< MIT 前馈力矩，N·m。 */
  float kp;                /**< MIT 刚度，N·m/deg。 */
  float kd;                /**< MIT 阻尼，N·m·s/deg。 */
  float velocityLimit;     /**< 位置速度模式的非负速度上限，deg/s。 */
} motor_dm_command_t;

/** 新鲜的协议反馈；所有字段整体有效，机械量以产品输出轴为准。 */
typedef struct {
  uint32_t receivedAtMs;      /**< 接收时刻，RTOS 毫秒。 */
  float position;             /**< deg，不承诺连续多圈。 */
  double accumulatedPosition; /**< 累计位移，deg；以首次自动或后续显式 reset 时的反馈为零点。 */
  float velocity;             /**< deg/s。 */
  float torque;               /**< N·m，设备估计值。 */
  float motorTemperature;     /**< °C。 */
  float driverTemperature;    /**< °C。 */
  uint8_t deviceStatus;       /**< 0 停用，1 使能，其他值为设备故障状态。 */
} motor_dm_measure_t;

/** @cond MOTOR_STORAGE
 * 完整存储布局仅供静态分配，字段由组件维护。
 */
typedef enum {
  MOTOR_DM_UNREGISTERED,
  MOTOR_DM_IDLE,
  MOTOR_DM_ENABLE_PENDING,
  MOTOR_DM_ENABLE_WAIT,
  MOTOR_DM_READY,
  MOTOR_DM_ACTIVE,
  MOTOR_DM_DISABLE_PENDING,
  MOTOR_DM_DISABLE_WAIT,
  MOTOR_DM_CLEAR_PENDING,
  MOTOR_DM_CLEAR_WAIT,
} motor_dm_phase_t;

typedef enum {
  MOTOR_DM_PROTOCOL_UNCHECKED,
  MOTOR_DM_PROTOCOL_CHECKING,
  MOTOR_DM_PROTOCOL_VERIFIED,
  MOTOR_DM_PROTOCOL_MISMATCH,
  MOTOR_DM_PROTOCOL_TIMEOUT,
} motor_dm_protocol_state_t;

/** @endcond */

/** 单台电机存储；对象须零初始化且登记后持续有效，字段只能由组件维护。 */
typedef struct motor_dm {
  /** @cond MOTOR_STORAGE */
  motor_dm_config_t config;
  motor_dm_measure_t measure;
  motor_dm_command_t command;
  uint16_t lastPositionRaw; /* 原始位置编码基准。 */
  watchdog_t *feedbackWatchdog;
  unsigned char initialResetPending; /* 首次满足复位条件的反馈自动复位，成功后不再自动恢复。 */
  unsigned char enableResetPending;  /* 在线状态发起使能后，核对及使能确认完成时重新建立基准。 */
  unsigned char online;
  motor_dm_phase_t phase;
  uint32_t requestedAtMs;     /* 管理请求开始时间，用于总超时。 */
  uint32_t firstEnqueuedAtMs; /* 首次成功入队时间，用于拒绝旧反馈确认。 */
  uint32_t lastEnqueuedAtMs;  /* 最近成功入队时间，用于重试间隔。 */
  motor_dm_protocol_state_t protocolState;
  uint8_t protocolIndex; /* 依次核对 CTRL_MODE、PMAX、VMAX、TMAX。 */
  unsigned char protocolWaiting;
  uint32_t protocolStartedAtMs;
  uint32_t protocolFirstEnqueuedAtMs;
  uint32_t protocolLastEnqueuedAtMs;
  /** @endcond */
} motor_dm_t;

/** 在 RTOS 任务中、调度未锁定时初始化一次，须先于本模块电机登记。
 * 创建 AboveNormal 优先级 dmMotor 线程，栈 512 个 32 位字，周期 1 ms；重复初始化或创建失败停机。
 * 不登记电机，空线程不提交 CAN 帧；后续支持在运行期追加对象。
 */
void motor_dm_init(void);

/** 登记调用方持有的对象，要求已经调用 motor_dm_init；协议核对可能先于本函数返回开始。
 * 登记后等待协议核对通过，在 IDLE/READY 收到新鲜、无故障且通过丢帧检查的反馈时自动完成首次 reset，不自动使能。
 * @param[in,out] motor 零初始化、持续有效的对象，禁止重复登记和复制。
 * @param[in] config 非空配置，登记时复制，不发送运动命令。
 */
void motor_dm_create(motor_dm_t *motor, const motor_dm_config_t *config);
/** 读取 CAN 回调发布的一致测量快照。
 * @param[in,out] motor 已登记对象。
 * @param[out] out 非空输出，失败时保持不变。
 * @return 首次自动或后续显式 reset 后测量整体在线时返回 1；故障或连续性丢失返回 0。
 */
int motor_dm_getMeasure(motor_dm_t *motor, motor_dm_measure_t *out);
/** 提交登记模式的最新命令。
 * @param[in,out] motor 已登记对象。
 * @param[in] command 非空命令，只校验并使用当前模式需要的字段。
 * @return 0 已保存；-1 未确认使能、故障、离线或超限。
 */
int motor_dm_submit(motor_dm_t *motor, const motor_dm_command_t *command);
/** 请求使能，须曾通过协议核对，允许无运动反馈时启动；本次先重新核对，再发送使能请求。
 * 核对及使能共享 500 ms 请求期限，核对或使能失败转停用；请求按 20 ms 重试。
 * 请求前在线时，使能确认后自动 reset；请求期间停用、超时或故障取消自动复位，不解除故障离线锁定。
 * @param[in,out] motor 已登记对象。
 * @return 0 请求接受/已就绪；-1 尚未核对成功、当前故障或其他请求未完成。重复请求不续期。
 */
int motor_dm_requestEnable(motor_dm_t *motor);
/** 请求清故障，不自动使能；须有新鲜的非使能反馈且无运动目标。
 * @param[in,out] motor 已登记对象。
 * @return 0 请求接受；-1 状态不允许；500 ms 无确认转停用。
 */
int motor_dm_requestClearFault(motor_dm_t *motor);
/** 清除目标并请求电调停用；dmMotor 线程每 20 ms 重试到确认，不改变测量在线状态。
 * @param[in,out] motor 已登记对象；不能撤回硬件邮箱中的帧。
 */
void motor_dm_stop(motor_dm_t *motor);
/** 同步复位：以最近合法新鲜反馈重建累计零点，不自动使能。
 * @param[in,out] motor 已登记对象。
 * @return IDLE/READY 且反馈无故障、有效时恢复在线并返回 1；否则返回 0。
 * 正在输出时先请求停用并返回 0；无有效基准时保持离线。重连不自动恢复在线。
 * 协议核对失败或超时时重新开始核对并返回 0；须等待核对和新反馈后再次显式复位。
 */
int motor_dm_reset(motor_dm_t *motor);

#endif /* RMCB_MOTOR_DM_H_ */
