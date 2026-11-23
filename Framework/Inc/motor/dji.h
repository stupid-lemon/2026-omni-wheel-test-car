/**
 * @file motor/dji.h
 * @brief 调用方持有对象的 DJI C610/C620/GM6020 电机组件。
 * @details 先 motor_dji_init，再登记零初始化且持续有效的对象；允许运行期追加，无注销、销毁或模式切换。
 * 登记后不得复制、移动或改字段。业务接口由调用方串行使用，禁止 ISR；controller 运行期间由控制线程独占。
 * 节点停止/复位请求完成并确认不再计算后，业务可接管驱动复位，再发布目标并启动节点。
 * CAN 任务解析并更新原始反馈与累计刻度，无组件原始帧队列；getMeasure 从同一原始快照换算后写入调用方输出，不缓存测量，read 不推进解析。
 * 回调、业务及发送线程用短时调度锁同步，不屏蔽 ISR、不阻塞；发送逐组持锁，发送线程由 motor_dji_init 创建。
 *
 * ## 坐标与反馈
 * position/velocity 以产品输出轴为准，单位 deg、deg/s；额外传动由上层处理。
 * feedback 中的 angle/speed 保留协议原始值，不应用方向、零位或减速比。
 * totalAngle 累计原始转子刻度，不应用方向或软件零位；整数跨圈差分直接使用前后 angle。
 * position 由累计转子刻度换算并减去 direction × zeroPosition。reset 成功后累计刻度清零。
 * reductionRatio 为转子/输出轴转数，GM6020 通常为 1。
 * 当前仅读取转子编码器，无独立输出轴编码器；zeroPosition 仅在 reductionRatio 为 1 时有效，否则须为 0。
 * 调用方保证相邻反馈间转子位移小于半圈；驱动不能检测半圈歧义、设备重启或位置重置。 不读取 CAN 诊断统计，丢帧不单独触发离线。
 * djiMotor 检查到反馈超时时仅标记离线，发送零电流，后续反馈不自动恢复在线；原始累计不随离线冻结。
 * receivedAtMs 判断反馈时效，未收包槽初始化为过期时间；online 表示测量整体有效。reset 仅按 receivedAtMs 检查反馈是否新鲜。
 * 接收时间为 ISR 搬运的 RTOS 毫秒，非设备采样时间；超时宏范围为 (0, 2^31) ms。
 * 测量失败保留输出，分次读取不保证同帧。create 阻塞等待有效反馈并 reset 建零点，返回后可提交电流，禁止 read 失败时自动循环 reset。
 *
 * ## 电流与发送
 * C610 的 ±10000 对应 ±10 A，C620 的 ±16384 对应 ±20 A，GM6020 的 ±16384 对应 ±3 A。
 * GM6020 须预先支持电流模式，驱动不升级或切换模式；反馈电流比例未知，不换算 A。反馈电流和温度仅供调试器观察 feedback。
 * C610/C620 用 0x200/0x1FF，GM6020 用 0x1FE/0x2FE，按总线、命令 ID、槽位组帧。
 * 命令组独占，未登记槽填零，每周期每组提交一次；零电流不等于失能。
 * 初始化时每路 CAN 占一个 0x200/0x7f0 标准帧订阅，仅处理 0x201..0x20b；同范围其他设备反馈须由整车规划避让。
 * CAN 反馈与命令地址不登记端点，收发交叉、跨组件和外部设备的地址冲突由调用方保证不存在。
 * 每组占一个最新帧槽和命令组表项，每路 CAN 最新帧槽预算为 8；组内槽位冲突仍由驱动检查。
 * 调用方保证浮点配置、电流有限，实际反馈范围内换算可表示、非零比例不下溢；模块不检查有限性。
 * setCurrent 的目标有效期由驱动管理，组帧时超期槽填零，保持在线，无须 reset；零电流仍受反馈超时约束。
 * setCurrent 在提交时应用方向并四舍五入为协议整数电流，只保存量化结果；组帧直接比较命令截止时间，不判断量化值是否为零。
 * 离线时忽略设置，保留旧目标且不续期；超限调用 debug_panic，不静默裁剪。
 * 非法对象/配置、重复登记、预算耗尽调用 debug_panic。
 * 任务先检查所有命令组，再发送所有命令组；离线或组帧时已超时的命令发送零电流，检查不修改协议命令值。
 * 提交/停止撤销整组待发帧，下轮重建；CAN 软件帧截止为本次组帧时刻后 20 ms，不再按槽位期限缩短。
 * 普通 FIFO 禁写预留 ID；bus-off 清除最新待发帧，硬件邮箱帧不保证撤回。
 * 提交成功仅表示软件接收，非总线 ACK 或设备执行。控制任务停止刷新后，目标按驱动期限失效。
 * 反馈时效检查和组帧时的命令期限判断仅由 djiMotor 线程推进，get/setCurrent 只读取 online，不主动刷新状态；检测延迟依赖线程调度；命令有效期与反馈超时由驱动统一定义，系统级故障策略由调用方处理。
 */
#ifndef RMCB_MOTOR_DJI_H_
#define RMCB_MOTOR_DJI_H_

#include "bsp/can.h"
#include "core/watchdog.h"
#include <stdint.h>

/** 本驱动全部电机的反馈超时，单位 ms。 */
#define MOTOR_DJI_FEEDBACK_TIMEOUT_MS 100U

/** 电流目标有效期，单位 ms，每次成功设置后续期。 */
#define MOTOR_DJI_COMMAND_TIMEOUT_MS 20U

/** 电机与电调组合。 */
typedef enum {
  MOTOR_DJI_M2006,  /**< M2006 + C610。 */
  MOTOR_DJI_M3508,  /**< M3508 + C620。 */
  MOTOR_DJI_GM6020, /**< GM6020，电流模式要求支持该模式的固件。 */
} motor_dji_model_t;

/** 单台登记配置，登记时读取并生成运行参数，不保留配置指针。 */
typedef struct {
  float zeroPosition; /**< 软件零位，原生坐标 deg；仅 reductionRatio 为 1 时有效，否则须为 0。 */
  float reductionRatio;    /**< 转子转数/产品输出轴转数，正数。 */
  can_t bus;          /**< CAN 总线。 */
  motor_dji_model_t model; /**< 型号。 */
  int8_t direction;   /**< +1 或 -1。 */
  uint8_t deviceId;        /**< C610/C620 为 1..8；GM6020 为 1..7。 */
} motor_dji_config_t;

/** 各型号共有的输出轴运动测量快照。
 * position/velocity 由 totalAngle/speed 作坐标和单位换算。
 * getMeasure 成功时计算到调用方输出，失败保留输出；累计刻度由 CAN 任务推进。 */
typedef struct {
  float position;             /**< 连续多圈位置，deg。 */
  float velocity;             /**< deg/s。 */
} motor_dji_measure_t;

/** 调试器只读观察的设备反馈；原始字段不应用方向、减速比或软件零位。
 * 初始化后所有匹配的合法反馈均更新，按最短编码器差累计，不依赖登记或在线状态；前帧接收时间仍新鲜时累计角差，否则只重建基准。
 * 非法帧将 receivedAtMs 置为过期时间；下一合法帧只重建差分基准，保留累计量。reset 成功才清零累计。
 * 跨越丢帧或长间隔的累计连续性不保证，不保证直接观察的跨字段一致性。 */
typedef struct {
  int64_t totalAngle; /**< 原始累计转子刻度，8192 刻度/转子圈；reset 成功后清零。 */
  uint32_t receivedAtMs; /**< 最近合法反馈的 ISR 接收时刻，RTOS 毫秒；初始化或非法帧后置为已过期时间。 */
  uint16_t angle;    /**< 最近合法帧的原始转子编码器值，0..8191；差分基准有效性由 receivedAtMs 判断。 */
  int16_t speed;     /**< 原始转子转速，RPM。 */
  int16_t current;       /**< 协议电流整数，非 A；GM6020 反馈比例未定义。 */
  uint8_t temperature;   /**< 协议温度字节，M3508/GM6020 单位 °C；M2006 对应字节无温度语义。 */
} motor_dji_feedback_t;

/** 调试器只读观察，按 [bus][反馈 ID - 0x200] 索引；下标 0 不使用；receivedAtMs 初始为已过期时间，其余初始为零。未登记槽也接收原始反馈。
 * 不保证直接观察的时效或跨字段一致性，业务通过 getMeasure 获取有效快照。
 */
extern motor_dji_feedback_t motor_dji_feedback[CAN_COUNT][12];

/** 单台电机存储；对象须零初始化且登记后持续有效，字段只能由组件维护。 */
typedef struct motor_dji {
  /** @cond MOTOR_STORAGE */
  motor_dji_feedback_t *feedback; /* 登记时绑定的固定反馈槽。 */
  const watchdog_t *feedbackOnline;
  float positionOffset_deg; /* 软件零位乘方向，位置换算时减去。 */
  float positionScale; /* 单圈与累计转子刻度到输出轴 deg，含方向。 */
  float velocityScale; /* 转子 RPM 到输出轴 deg/s，含方向。 */
  float commandScale; /* A 到协议电流整数的换算系数，含方向。 */
  float currentLimit; /* 允许的电流绝对值上限，A。 */
  uint32_t commandExpiresAtMs; /* 定时命令截止时刻，RTOS 毫秒。 */
  int16_t commandCurrent; /* 已应用方向并量化的协议电流，发送时直接组帧。 */
  uint16_t commandId; /* 所属命令组的 CAN ID，登记时确定。 */
  can_t bus;
  motor_dji_model_t model;
  unsigned char online; /* 反馈超时锁定离线；发送阶段按在线状态和命令期限决定是否填零电流。 */
  /** @endcond */
} motor_dji_t;

/** 在 RTOS 任务中、调度未锁定时初始化一次，须先于本模块电机登记。
 * 创建 AboveNormal 优先级 djiMotor 线程，栈 512 个 32 位字，每轮处理后延时 1 ms；创建失败停机。初始化顺序和单次调用由调用方保证，不重复检查。
 * 初始化反馈槽并注册各 CAN 总线的统一接收回调，未登记电机也保存原始反馈。
 * 不登记控制对象，空发送线程不提交 CAN 帧；后续支持在运行期追加对象。
 */
void motor_dji_init(void);

/** 登记调用方持有的对象，要求已经调用 motor_dji_init；发送线程可能先于本函数返回处理该对象。
 * 绑定已有反馈槽，阻塞等待满足新鲜度检查的合法反馈（可为登记前收到的新鲜反馈），完成首次 reset 后返回；无反馈时持续等待，无超时。
 * 等待期间每 1 ms 让出调度，不持调度锁；调用方不得在外部持有调度锁。
 * @param[in,out] motor 零初始化、持续有效的对象，禁止重复登记和复制。
 * @param[in] config 非空配置，仅登记时读取，不发送运动命令。
 */
void motor_dji_create(motor_dji_t *motor, const motor_dji_config_t *config);
/** 锁内检查 online 并取得同一原始快照，锁外换算后写入输出，不缓存测量。
 * 位置和速度来自同一反馈帧；不主动检查时效或更新状态，有效性以取得快照时的 online 为准。
 * @param[in,out] motor 已登记对象。
 * @param[out] out 非空快照；失败时保持不变。
 * @return 取得原始快照时 online 为 1 则成功，否则返回 0。
 * @deprecated 分别读取时请使用 motor_dji_getPosition_deg() 和 motor_dji_getVelocity_deg_s()。
 */
int motor_dji_getMeasure(motor_dji_t *motor, motor_dji_measure_t *out);
/** 读取输出轴连续位置，任务上下文及在线判据与 getMeasure 相同；分次读取不保证同帧。
 * @param[in] motor 已登记对象。
 * @param[out] out 非空输出，单位 deg；失败保持不变。
 * @return 读取时 online 为 1 则成功，否则返回 0。
 */
int motor_dji_getPosition_deg(const motor_dji_t *motor, float *out);
/** 读取输出轴连续位置，单位 rad，其余契约同 getPosition_deg。 */
int motor_dji_getPosition_rad(const motor_dji_t *motor, float *out);
/** 读取原始转子编码器值（0..8191）；在线返回 1，离线返回 0 并保留非空输出。 */
int motor_dji_getAngle(const motor_dji_t *motor, uint16_t *out);
/** 读取原始累计转子编码器计数，每圈 8192 刻度，reset 成功后清零。
 * @param[in] motor 已登记对象。
 * @param[out] out 非空输出；失败保持不变。
 * @return 在线返回 1，离线返回 0。
 */
int motor_dji_getTotalAngle(const motor_dji_t *motor, int64_t *out);
/** 读取输出轴速度，契约同 getPosition_deg。
 * @param[in] motor 已登记对象。
 * @param[out] out 非空输出，单位 deg/s；失败保持不变。
 * @return 读取时 online 为 1 则成功，否则返回 0。
 */
int motor_dji_getVelocity_deg_s(const motor_dji_t *motor, float *out);
/** 读取输出轴速度，单位 rad/s，其余契约同 getVelocity_deg_s。 */
int motor_dji_getVelocity_rad_s(const motor_dji_t *motor, float *out);
/** 读取输出轴速度，单位 rpm，其余契约同 getVelocity_deg_s。 */
int motor_dji_getVelocity_rpm(const motor_dji_t *motor, float *out);
/** 读取原始转子转速（rpm，有符号）；在线返回 1，离线返回 0 并保留非空输出。 */
int motor_dji_getSpeed(const motor_dji_t *motor, int16_t *out);
/** 设置最新电流目标，驱动从成功设置时刻起续期 MOTOR_DJI_COMMAND_TIMEOUT_MS。
 * 目标到期在组帧时发送零电流，保持在线；失败不续期。
 * @param[in,out] motor 已登记对象。
 * @param[in] current_A 有限目标电流，组件方向，单位 A；超限调用 debug_panic。
 * 离线时保留原目标和期限。
 */
void motor_dji_setCurrent(motor_dji_t *motor, float current_A);
/** 撤销目标和所在组的 CAN 待发帧；发送线程下轮重新组帧并在该槽发送零。
 * @param[in,out] motor 已登记对象；不等价于电调失能。
 */
void motor_dji_stop(motor_dji_t *motor);
/** 同步复位：清零命令，以最近一次合法、新鲜反馈建立累计零点并恢复在线。
 * 首次 reset 由 create 阻塞等待有效反馈后完成；此后离线须显式调用，新反馈不会自行解除离线。
 * 复位使用最近合法反馈的接收时间判断时效；非法帧使接收时间过期，不检测速度异常或累计位置跳变。
 * @param[in,out] motor 已登记对象。
 * @return 基准有效时返回 1；无新鲜反馈时返回 0。
 * 失败保持离线和零命令；不等待新帧，不修改设备零位。
 */
int motor_dji_reset(motor_dji_t *motor);

#endif /* RMCB_MOTOR_DJI_H_ */
