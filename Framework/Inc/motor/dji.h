/**
 * @file motor/dji.h
 * @brief 调用方持有对象的 DJI C610/C620/GM6020 电机组件。
 * @details 先 motor_init，再登记零初始化 static 对象；允许运行期追加，无协议独立 init、注销、销毁或模式切换。
 * 登记后不得复制、移动或改字段。业务接口由调用方串行使用，禁止 ISR；controller 运行期间由控制线程独占。
 * 节点停止/复位请求完成并确认不再计算后，业务可接管驱动复位，再发布目标并启动节点。
 * CAN 任务直接解析、发布测量与累计位置，无组件原始帧队列，read 不推进解析。
 * 回调、业务及发送线程用短时调度锁同步，不屏蔽 ISR、不阻塞；发送逐组持锁，服务见 motor/service.h。
 *
 * ## 坐标与反馈
 * 位置/速度以产品输出轴为准，单位 deg、deg/s；额外传动由上层处理。
 * 位置 = direction × (原生位置 − zeroPosition)，命令逆变换，不写设备零位。
 * reductionRatio 为转子/输出轴转数，GM6020 通常为 1；position
 * 保留协议范围，累计位置按编码器整数差展开，不受软件零位影响。 maxVelocity
 * 为实际运动保守上界，结合减速比、反馈间隔及额外 1 ms 量化余量判断半圈歧义。 不补偿采样或 ISR
 * 延迟，也不能识别反馈间的设备重启或位置重置。 CAN 队列/FIFO 丢帧使同总线尚未越过丢帧时刻的测量保守失效。
 * 丢帧、非法反馈、超时或异常跳变锁定离线、清零目标并冻结累计位移，后续反馈不自动恢复。
 * hasFeedback 表示已有合法基准，online 表示测量整体有效。reset 要求新鲜反馈严格晚于有效窗口内最近丢帧，同毫秒也拒绝。
 * 接收时间为 ISR 搬运的 RTOS 毫秒，非设备采样时间；超时宏范围为 (0, 2^31) ms。
 * 测量失败保留输出，分次读取不保证同帧。登记后等合法反馈、显式 reset 建零点再提交电流，禁止 read 失败时自动循环 reset。
 *
 * ## 电流与发送
 * C610 的 ±10000 对应 ±10 A，C620 的 ±16384 对应 ±20 A，GM6020 的 ±16384 对应 ±3 A。
 * GM6020 须预先支持电流模式，驱动不升级或切换模式；反馈电流比例未知，不换算 A。反馈电流和温度仅供调试器观察。
 * C610/C620 用 0x200/0x1FF，GM6020 用 0x1FE/0x2FE，按总线、命令 ID、槽位组帧。
 * 命令组独占，未登记槽填零，每周期每组提交一次；零电流不等于失能。
 * 每设备占一个 CAN 端点和精确订阅，每组占一个最新帧槽和发送项；每路 CAN 预算各 8。
 * 调用方保证浮点配置、电流有限，实际反馈范围内换算可表示、非零比例不下溢；模块不检查有限性。
 * submit 的目标持续到替换、停止或故障；submitUntil 的目标到期清零并锁定离线，须显式 reset。
 * 超限或截止时刻无效返回 -1 并保留旧目标，不静默裁剪。
 * 非法对象/配置、重复登记、预算耗尽调用 debug_panic。
 * 提交/停止撤销整组待发帧，下轮重建；截止取有效槽最早反馈期限、命令期限与本次处理后 20 ms 的最早值。
 * 普通 FIFO 禁写预留 ID；bus-off 清除最新待发帧，硬件邮箱帧不保证撤回。
 * 提交成功仅表示软件接收，非总线 ACK 或设备执行。控制任务停止时，未指定期限的目标仍持续发送。
 * 命令到期处理依赖 motor 线程运行；目标新鲜度、设备超时、电流限制及系统级故障策略由调用方配置。
 */
#ifndef RMCB_MOTOR_DJI_H_
#define RMCB_MOTOR_DJI_H_

#include "bsp/can.h"
#include <stdbool.h>
#include <stdint.h>

/** 本驱动全部电机的反馈超时，单位 ms。 */
#define MOTOR_DJI_FEEDBACK_TIMEOUT_MS 100U

/** 电机与电调组合。 */
typedef enum {
  MOTOR_DJI_M2006,  /**< M2006 + C610。 */
  MOTOR_DJI_M3508,  /**< M3508 + C620。 */
  MOTOR_DJI_GM6020, /**< GM6020，电流模式要求支持该模式的固件。 */
} motor_dji_model_t;

/** 单台登记配置，复制到对象，之后不可更改。 */
typedef struct {
  can_t bus;          /**< CAN 总线。 */
  int8_t direction;   /**< +1 或 -1。 */
  float zeroPosition; /**< 软件零位，产品输出轴原生坐标 deg。 */
  float maxVelocity;  /**< 实际运动的保守绝对速度上界，正数，deg/s，用于累计连续性判断。 */
  motor_dji_model_t model; /**< 型号。 */
  uint8_t deviceId;        /**< C610/C620 为 1..8；GM6020 为 1..7。 */
  float reductionRatio;    /**< 转子转数/产品输出轴转数，正数。 */
  float outputLimit; /**< 对称电流限幅，A，范围 0..型号电流上限；零仅允许提交零电流。 */
} motor_dji_config_t;

/** 各型号共有的运动测量快照；机械量以产品输出轴为准。 */
typedef struct {
  uint32_t receivedAtMs;      /**< 接收时刻，RTOS 毫秒。 */
  float position;             /**< deg，不承诺连续多圈。 */
  float velocity;             /**< deg/s。 */
  double accumulatedPosition; /**< 连续累计位移，deg；首次样本或重置后的基准为零。 */
} motor_dji_measure_t;

/** 调试器观察的原始反馈；不应用方向、减速比或软件零位，不供业务读取。 */
typedef struct {
  uint32_t receivedAtMs; /**< 最近合法反馈的 ISR 接收时间，ms。 */
  int64_t totalAngle;    /**< 编码器累计刻度，8192 刻度/转子圈；初值为零，reset 成功后清零。 */
  uint16_t angle;        /**< 当前编码器值，0..8191。 */
  int16_t speed;         /**< 原始转子转速，RPM。 */
  int16_t current;       /**< 协议电流整数，非 A；GM6020 反馈比例未定义。 */
  uint8_t temperature;   /**< M3508/GM6020 温度，°C；M2006 无此反馈，保持零。 */
} motor_dji_feedback_t;

/** 仅供调试器只读观察，按 [bus][反馈 ID - 0x200] 索引，下标 0 和未登记项为零。
 * 只发布通过校验的反馈；离线时仍更新合法反馈的单帧数据，累计刻度冻结。
 * 离线合法样本只更新编码器基准，不累计位移，也不恢复在线；reset 成功后从最近基准重新累计。
 * 调试表不参与业务有效性判断；直接观察不检查时效或保证跨字段一致，业务使用 motor_dji_read。
 */
extern volatile motor_dji_feedback_t motor_dji_feedback[CAN_COUNT][12];

/** 单台电机存储；定义为零初始化 static 对象，字段只能由组件维护。 */
typedef struct motor_dji {
  /** @cond MOTOR_STORAGE */
  motor_dji_config_t config;
  motor_dji_measure_t measure;
  float targetCurrent;         /* 目标电流，组件方向，A。 */
  uint32_t commandExpiresAtMs; /* 定时命令截止时刻，RTOS 毫秒。 */
  bool commandTimed;           /* 当前命令使用截止时刻。 */
  uint16_t lastEncoder;        /* 原始编码器基准；累计差分不经过软件零位和 float 位置。 */

  bool hasFeedback; /* 已收到合法反馈，可在新鲜度检查后用作复位基准。 */
  bool online;      /* 全部测量有效；故障后锁定为 false，须显式 reset。 */
  /** @endcond */
} motor_dji_t;

/** 登记调用方持有的对象，要求已经调用 motor_init；发送线程可能先于本函数返回处理该对象。
 * @param[in,out] motor 零初始化、持续有效的对象，禁止重复登记和复制。
 * @param[in] config 非空配置，登记时复制，不发送运动命令。
 */
void motor_dji_create(motor_dji_t *motor, const motor_dji_config_t *config);
/** 读取 CAN 回调发布的一致测量快照。
 * @param[in,out] motor 已登记对象。
 * @param[out] out 非空快照；失败时保持不变。
 * @return 反馈新鲜且累计位置有效时返回 true，否则返回 false。
 */
bool motor_dji_read(motor_dji_t *motor, motor_dji_measure_t *out);
/** 提交最新电流目标。
 * @param[in,out] motor 已登记对象。
 * @param[in] current 目标电流，组件方向，单位 A；受登记时的 outputLimit 限制。
 * @return 0 已保存；-1 离线或超限；失败不替换目标。
 */
int motor_dji_submit(motor_dji_t *motor, float current);
/** 提交有截止时刻的最新电流；不自动续期，禁止已到期目标恢复输出。
 * 到期由读取、接收回调或 motor 发送线程清零目标并锁定离线，后续新反馈和提交不自动恢复。
 * 待发组帧也受本目标期限约束；到期不能撤回已进入硬件邮箱的命令。
 * @param[in,out] motor 已登记对象。
 * @param[in] current 组件方向的电流，A，受 outputLimit 限制。
 * @param[in] expiresAtMs RTOS 毫秒截止时刻，须在当前时刻之后且距离小于 2^31 ms。
 * @return 0 已保存；-1 离线、超限或期限无效，失败不替换目标。
 */
int motor_dji_submitUntil(motor_dji_t *motor, float current, uint32_t expiresAtMs);
/** 撤销目标和所在组的 CAN 待发帧；发送线程下轮重新组帧并在该槽发送零。
 * @param[in,out] motor 已登记对象；不等价于电调失能。
 */
void motor_dji_stop(motor_dji_t *motor);
/** 同步复位：清零命令，以最近一次合法、新鲜反馈建立累计零点并恢复在线。
 * 登记后和离线后都须显式调用；新反馈不会自行解除离线。
 * 非法长度、编码器越界、速度异常或累计跳变后，须先收到后续合法反馈才允许复位。
 * @param[in,out] motor 已登记对象。
 * @return 基准有效时返回 true；无新鲜反馈、速度异常或样本未越过最近丢帧时返回 false。
 * 失败保持离线和零命令；不等待新帧，不修改设备零位。
 */
bool motor_dji_reset(motor_dji_t *motor);

#endif /* RMCB_MOTOR_DJI_H_ */
