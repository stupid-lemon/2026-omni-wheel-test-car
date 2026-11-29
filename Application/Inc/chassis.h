/**
 * @file chassis.h
 * @brief 四轮全向底盘：车体速度 -> 四轮转速 -> 转速闭环。
 *
 * 支持两种布局，由 chassis.c 顶部的 CHASSIS_LAYOUT_X 切换：
 *
 * 十字型（0）：轮子在正前 / 正后 / 正左 / 正右
 *
 *              A 正前
 *              │
 *     D 正左 ──┼── B 正右
 *              │
 *              C 正后
 *
 *   vx 前后 -> 只有 A、C 转；vy 左右 -> 只有 B、D 转；wz 四轮同向。
 *
 * X 型（1）：四个轮子装在 45° 的四个角，解算坐标系整体旋转 45°
 *
 *        A ╲      ╱ B
 *           ╲    ╱
 *           ╱    ╲
 *        D ╱      ╲ C
 *
 *   平移时四个轮子一起参与（这也是和十字型最直观的区别），wz 仍是四轮同向。
 *
 * 编号顺时针 A -> B -> C -> D，本车实测：相对的两台是 ID1/ID2 和 ID3/ID4，
 * 对应 A=1、B=4、C=2、D=3（ID 与物理位置不是按顺序装的，见 chassis.c 里的说明）。
 *
 * 约定（全工程统一，不得随意更改）：
 *   x 向前、y 向左、wz 逆时针为正；速度单位 m/s、rad/s，轮速 deg/s，电流 A。
 */
#ifndef RMCB_APP_CHASSIS_H_
#define RMCB_APP_CHASSIS_H_

#include <stdbool.h>

#include "algorithm/pid.h"
#include "motor/dji.h"

/** 轮子数量。 */
#define CHASSIS_WHEEL_COUNT 4U

/** 轮子编号，顺序与物理位置绑定。 */
typedef enum {
  CHASSIS_WHEEL_A = 0, /**< 正前，只负责横移。 */
  CHASSIS_WHEEL_B,     /**< 正右，只负责前后。 */
  CHASSIS_WHEEL_C,     /**< 正后，只负责横移。 */
  CHASSIS_WHEEL_D,     /**< 正左，只负责前后。 */
} chassis_wheel_t;

/** 调试器与遥测可读的底盘快照。 */
typedef struct {
  float targetDegS[CHASSIS_WHEEL_COUNT];   /**< 解算后的轮速目标，deg/s。 */
  float velocityDegS[CHASSIS_WHEEL_COUNT]; /**< 实测轮速，deg/s。 */
  float currentA[CHASSIS_WHEEL_COUNT];     /**< 实际下发的电流，A。 */
  float feedbackCurrentA[CHASSIS_WHEEL_COUNT]; /**< 电调回报的电流，A（C620 按 ±16384=±20 A 换算）。 */
  float vx;                                /**< 斜坡后的车体前进速度，m/s。 */
  float vy;                                /**< 斜坡后的车体左移速度，m/s。 */
  float wz;                                /**< 斜坡后的车体角速度，rad/s。 */
  bool enabled;                            /**< 是否已使能。 */
  bool feedbackValid;                      /**< 四轮反馈是否齐全。 */
  bool ready;                              /**< 四台电调是否都已登记（缺件时为 false）。 */
  uint8_t readyMask;                       /**< bit0..3 分别对应 A/B/C/D 是否已登记。 */
} chassis_telemetry_t;

/** 底盘对象。调用方分配并零初始化，字段只由本模块维护。 */
typedef struct chassis {
  motor_dji_t motor[CHASSIS_WHEEL_COUNT];
  pid_t pid[CHASSIS_WHEEL_COUNT];
  float targetDegS[CHASSIS_WHEEL_COUNT];
  float velocityDegS[CHASSIS_WHEEL_COUNT];
  float currentA[CHASSIS_WHEEL_COUNT];
  float ffPrevTarget[CHASSIS_WHEEL_COUNT]; /**< 上一周期目标，用来估目标角加速度。 */
  float ffAccel[CHASSIS_WHEEL_COUNT];      /**< 低通后的目标角加速度，deg/s²。 */
  float ffCurrentA[CHASSIS_WHEEL_COUNT];   /**< 本周期前馈电流，A（诊断用）。 */
  float vx;
  float vy;
  float wz;
  unsigned char enabled;
  unsigned char feedbackValid;
  unsigned char readyMask;
  unsigned char brakeMask; /**< bit0..3：该轮是否处于主动制动（带滞回）。 */
} chassis_t;

/**
 * 初始化底盘：只启动电机驱动，不等待电调。
 * 四台电调谁先上线就在 update 里登记谁；缺件时照常跑循环，补上线后自动恢复，不需要复位。
 * 只能在任务上下文调用一次。
 * @param[in,out] chassis 零初始化对象。
 */
void chassis_init(chassis_t *chassis);

/** 四台电调是否都已登记。未登记时 update 不会输出电流。 */
bool chassis_isReady(const chassis_t *chassis);

/**
 * 只补齐还没登记的电调，不做解算、不写电流。
 * 给绕过 chassis_update() 的模式（辨识 / 阶跃测试）用，保证 motor[] 与 pid[] 已就绪。
 * @return 四台是否都已登记。
 */
bool chassis_poll(chassis_t *chassis);

/** 使能输出：清零斜坡与 PID 历史。 */
void chassis_start(chassis_t *chassis);

/** 撤销输出：四轮电流清零并复位 PID；再次 start 前不会输出。 */
void chassis_stop(chassis_t *chassis);

/**
 * 周期调用（建议 500 Hz）。
 * 输入车体目标速度，内部依次完成：加速度斜坡 -> 逆解 -> 等比限幅 -> 四轮转速闭环。
 * 未使能或反馈不齐时输出为零。
 * @param[in,out] chassis 已初始化的底盘。
 * @param[in] vx 前进速度，m/s。
 * @param[in] vy 左移速度，m/s。
 * @param[in] wz 逆时针角速度，rad/s。
 * @param[in] dt 本周期时长，秒，须大于 0。
 */
void chassis_update(chassis_t *chassis, float vx, float vy, float wz, float dt);

/** 复制一份快照供遥测/调试使用。 */
void chassis_getTelemetry(const chassis_t *chassis, chassis_telemetry_t *out);

#endif /* RMCB_APP_CHASSIS_H_ */
