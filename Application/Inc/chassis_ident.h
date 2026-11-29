/**
 * @file chassis_ident.h
 * @brief 轮系阻力模型辨识 / 台架与落地阶跃测试：上位机驱动的四轮激励 + 500 Hz 回传。
 *
 * ## 为什么单独一个模块
 * chassis_update() 里的斜坡、等比限幅、主动制动、积分分离，在"断流滑行"和"开环定电流"
 * 这两种试验里全都走不通（滑行要求电流恒为 0，制动会把它变成 -2.5 A）。所以辨识模式
 * **完全绕过 chassis_update()**，只复用已经登记好的 motor[] 和生产同款 pid[]——T1 恒速扫描
 * 必须用生产增益的 PID 才测得准。
 *
 * ## 上位机命令（ASCII，一行一条，'\n' 结束）
 *   ARM            进入辨识模式。四台电调齐了才生效；进入后电流清零、PID 复位。
 *   DIS            退出辨识模式，交还遥控。电流清零、PID 复位。
 *   W a b c d      四轮**转速闭环**，单位 deg/s，按 A B C D 顺序。用生产 PID。
 *   I a b c d      四轮**开环电流**，单位 A。绕过 PID，直接下发。
 *   V vx vy wz     车体速度阶跃，m/s / rad/s。走完整生产链路（斜坡 + 解算 + 限幅 + 闭环）。
 *   Z              断流滑行：四轮 0 A，PID 复位。用于测自由减速。
 *   O n v          单轮点动：只让第 n 轮（1..4 = A..D）以 v deg/s 转，其余三轮 0 A。
 *                  **不要求四轮齐全**——正是用来在没有全部电调时确认轮位标号的。
 *                  转速上限 CHASSIS_IDENT_SPOT_MAX_DEG_S，同样受死手开关与摇杆急停保护。
 * 任何一条**被识别的**命令都会续期死手开关。
 *
 * ## 安全
 * - **死手开关**：超过 CHASSIS_IDENT_LEASE_MS 没有新命令就自动断流（模式回 IDLE）。
 *   上位机必须持续以 >= 5 Hz 重发命令，USB 一断轮子立刻停。
 * - **遥控急停**：遥控在线时，任一路摇杆偏离中位超过 CHASSIS_IDENT_ESTOP_STICK 立即 DIS。
 *   遥控离线不算急停（台架试验时接收机可能是关的），但死手开关仍然有效。
 * - 开环电流与闭环输出都钳在 CHASSIS_IDENT_MAX_CURRENT_A。
 */
#ifndef RMCB_APP_CHASSIS_IDENT_H_
#define RMCB_APP_CHASSIS_IDENT_H_

#include <stdbool.h>
#include <stdint.h>

#include "chassis.h"

/** 死手开关超时，ms。上位机不刷新就断流。 */
#define CHASSIS_IDENT_LEASE_MS 250U
/** 摇杆偏离中位多少触发急停。 */
#define CHASSIS_IDENT_ESTOP_STICK 0.30f
/** 辨识模式下的电流硬上限，A。 */
#define CHASSIS_IDENT_MAX_CURRENT_A 10.0f
/** 单轮点动的转速上限，deg/s。只为看清"哪个轮子在转"，不需要快。 */
#define CHASSIS_IDENT_SPOT_MAX_DEG_S 600.0f
/** 回传帧通道数：t_ms、t_us余、四轮速度、四轮命令电流、四轮反馈电流、模式。 */
#define CHASSIS_IDENT_TELEMETRY_CHANNELS 19U
/** 回传帧长度：同步字 2 + 60 字节负载 + 校验 1 = 63，正好一个 USB 全速包。 */
#define CHASSIS_IDENT_FRAME_BYTES (2U + CHASSIS_IDENT_TELEMETRY_CHANNELS * 4U + 1U)

/** 模式码，随回传帧第 15 通道发出，上位机据此切段。 */
typedef enum {
  CHASSIS_IDENT_MODE_NORMAL = 0, /**< 遥控模式，未接管。 */
  CHASSIS_IDENT_MODE_IDLE = 1,   /**< 已 ARM，保持 0 A。 */
  CHASSIS_IDENT_MODE_WHEEL = 2,  /**< W：四轮转速闭环。 */
  CHASSIS_IDENT_MODE_CURRENT = 3,/**< I：四轮开环电流。 */
  CHASSIS_IDENT_MODE_COAST = 4,  /**< Z：断流滑行。 */
  CHASSIS_IDENT_MODE_BODY = 5,   /**< V：车体速度阶跃。 */
  CHASSIS_IDENT_MODE_SPOT = 6,   /**< O：单轮点动，用于确认轮位标号。 */
} chassis_ident_mode_t;

/**
 * 初始化。只在任务上下文调用一次。
 * @param[in,out] chassis 已 chassis_init 的底盘对象，本模块不持有所有权。
 */
void chassis_ident_init(chassis_t *chassis);

/**
 * 每个控制周期调用一次（500 Hz）。
 * 顺序：解析上位机命令 -> 急停检查 -> 死手检查 -> 按当前模式输出电压。
 * 未 ARM 时什么也不做，控制权归 robot_main.c 的遥控链路。
 * @param[in,out] chassis 底盘对象。
 * @param[in] dt 本周期时长，秒。
 * @param[in] sticks 三路摇杆 -1..1，顺序与 robot_main 一致（左右/前后/转向）。
 * @param[in] remoteOnline 遥控是否在线。
 */
void chassis_ident_poll(chassis_t *chassis, float dt, const float sticks[3], bool remoteOnline);

/** 是否已接管（ARM 且未 DIS）。为 true 时 robot_main 不得再调 chassis_update。 */
bool chassis_ident_isActive(void);

/** 当前模式码，用于回传与状态灯。 */
chassis_ident_mode_t chassis_ident_mode(void);

/** 四轮反馈电流，A，按 C620 反馈值换算。仅调试用，拟合一律用命令电流。 */
float chassis_ident_feedbackCurrent(unsigned wheel);

/** 单轮点动当前点的是哪一轮（0..3 = A..D）；非 O 模式返回值无意义。 */
unsigned chassis_ident_spotWheel(void);

#endif /* RMCB_APP_CHASSIS_IDENT_H_ */
