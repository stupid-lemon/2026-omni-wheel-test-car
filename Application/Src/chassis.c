#include "chassis.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

#include "algorithm/tools.h"
#include "core/os.h"
#include "debug/panic.h"

/* ============================ 一、实车参数 ============================ */

/** 轮子有效半径，mm：装上轮胎、整车压上去之后的滚动半径，不是轮子外径的一半。 */
#define CHASSIS_WHEEL_RADIUS_MM 75
/** 半轴距 l，mm：车体中心到前/后轮轴中心的距离，只影响自转项。 */
#define CHASSIS_HALF_WHEELBASE_MM 210
/** 半轮距 w，mm：车体中心到左/右轮轴中心的距离，只影响自转项。 */
#define CHASSIS_HALF_TRACK_MM 210
/* 三个值都只填整数 mm：下面的 #if 检查不支持浮点常量。 */

#if (CHASSIS_WHEEL_RADIUS_MM <= 0)
#error "CHASSIS_WHEEL_RADIUS_MM 未填写：实测轮子有效半径（mm）"
#endif
#if (CHASSIS_HALF_WHEELBASE_MM <= 0)
#error "CHASSIS_HALF_WHEELBASE_MM 未填写：实测半轴距 l（mm）"
#endif
#if (CHASSIS_HALF_TRACK_MM <= 0)
#error "CHASSIS_HALF_TRACK_MM 未填写：实测半轮距 w（mm）"
#endif

/* ============================ 二、限制与手感 ============================ */

/** 单轮转速上限，deg/s。14:1 减速箱下电机空载约 4020 deg/s（@输出轴），这里取物理上限。 */
#define CHASSIS_MAX_WHEEL_DEG_S 4000.0f
/** 单轮电流上限，A。1 A 只够空转，带不动整车；方向确认后改到 3 A 起步。 */
#define CHASSIS_CURRENT_LIMIT_A 10.0f
/** 车体线加速度上限，m/s^2。放开限制，靠电流上限兜底。 */
#define CHASSIS_LINEAR_ACCEL_MPS2 30.0f
/** 车体角加速度上限，rad/s^2。原 200 太猛：转向起步瞬间四轮目标一起跳到高速，
 *  前馈把 J·ω̇ 全给出来，手感就是"一冲"。降到 80 后满舵约 0.15 s 到位。 */
#define CHASSIS_ANGULAR_ACCEL_RPS2 80.0f
/** 减速时的车体线减速度上限，m/s^2。 */
#define CHASSIS_LINEAR_DECEL_MPS2 40.0f
/** 减速时的车体角减速度上限，rad/s^2。 */
#define CHASSIS_ANGULAR_DECEL_RPS2 120.0f

/* 主动制动：目标归零、轮子还在转的时候，用**恒定电流**反向制动。
 * 恒定电流 = 恒定转矩 = 恒定减速度，转速随时间线性下降；
 * 原来按转速比例给电流（0.6 + 0.008×v）会让高速段刹得猛、低速段刹得软，是指数衰减。 */
/** 进入制动的转速门限，deg/s。要明显高于静止时的测速噪声，否则会来回开关造成抖动。 */
#define CHASSIS_BRAKE_ENTER_DEG_S 80.0f
/** 退出制动的转速门限，deg/s（滞回）。低于噪声区就断开，剩下的靠摩擦停住。 */
#define CHASSIS_BRAKE_EXIT_DEG_S 40.0f
/** 制动电流，A（按整车惯量调，太大容易在停止瞬间反向冲一下）。 */
#define CHASSIS_BRAKE_CURRENT_A 2.5f
/** 1 = 制动电流按该轮实测摩擦补齐；0 = 四轮一律 2.5 A。
 *  四轮摩擦实测差 33%（i_c 0.273~0.363 A），一律 2.5 A 时摩擦小的轮刹得凶、
 *  摩擦大的轮刹得软，减速度不一致，停车瞬间车身会往一侧甩。 */
#define CHASSIS_BRAKE_FRICTION_ENABLE 1
/** 静止摩擦力补偿，A。0 表示关闭；低速爬不动时给 0.2~0.4，别太大否则会蠕动。
 *  已被下面的逐轮摩擦前馈取代，保留是为了能单独 A/B 对比。 */
#define CHASSIS_FRICTION_FF_A 0.0f
/** 1 = 四轮反馈缺一个就整车停车；0 = 缺的轮子输出 0，其余照常（只用于缺件调试）。 */
#define CHASSIS_REQUIRE_ALL_WHEELS 1

/* ======================= 摩擦/惯量前馈（台架实测） =======================
 * 2026-11-28 在架空的台架上用 chassis_ident 跑完 t1/t2/t3/t4 测出来的。
 *   I_ff = 摩擦表(|目标转速|)·sign(目标) + J·ω̇
 * 摩擦表是 16 个转速点的稳态电流（正反两方向取平均），直接查表插值，
 * 因为实测曲线不是直线：低速段电流涨得快、高速段几乎平（i_c+βω 拟合 R² 只有 0.6~0.85，
 * 换成 a+b√ω 能到 0.81~0.95，索性直接用实测点）。
 * 惯量项用"目标"的角加速度，不构成反馈环；J 取四轮中位数，实测 4.73~4.96e-4。 */
#define CHASSIS_FF_ENABLE 1
/** 转动惯量系数，A/(deg/s^2)。四轮 t3 阶跃法：4.73 / 4.82 / 4.88 / 4.96 e-4。 */
#define CHASSIS_FF_J_A_PER_DEG_S2 4.80e-4f
/** 加速度前馈的一阶低通时间常数，秒。目标分段跳变时不至于让电流跟着跳。 */
#define CHASSIS_FF_ACCEL_TAU_S 0.005f
/** 摩擦表点数。 */
#define CHASSIS_FF_POINTS 18U
/** 摩擦表横轴：轮速，deg/s。 */
static const float s_ffSpeed[CHASSIS_FF_POINTS] = {0.0f,   50.0f,  100.0f, 150.0f, 200.0f, 300.0f,
                                                   450.0f, 600.0f, 800.0f, 1000.0f, 1300.0f, 1600.0f,
                                                   2000.0f, 2400.0f, 2800.0f, 3200.0f, 3500.0f, 4000.0f};
/** 摩擦表纵轴：维持该转速需要的电流，A。行序 A/B/C/D。 */
static const float s_ffCurrent[CHASSIS_WHEEL_COUNT][CHASSIS_FF_POINTS] = {
    /* A 正前 */ {0.205f, 0.205f, 0.227f, 0.253f, 0.279f, 0.305f, 0.356f, 0.380f, 0.416f,
                  0.450f, 0.473f, 0.475f, 0.467f, 0.460f, 0.451f, 0.469f, 0.485f, 0.485f},
    /* B 正右 */ {0.195f, 0.195f, 0.221f, 0.251f, 0.279f, 0.324f, 0.376f, 0.417f, 0.458f,
                  0.491f, 0.525f, 0.552f, 0.566f, 0.571f, 0.620f, 0.601f, 0.607f, 0.607f},
    /* C 正后 */ {0.220f, 0.220f, 0.231f, 0.248f, 0.267f, 0.289f, 0.326f, 0.362f, 0.394f,
                  0.416f, 0.440f, 0.462f, 0.480f, 0.475f, 0.483f, 0.513f, 0.539f, 0.539f},
    /* D 正左 */ {0.261f, 0.261f, 0.290f, 0.318f, 0.347f, 0.392f, 0.439f, 0.478f, 0.535f,
                  0.588f, 0.614f, 0.616f, 0.636f, 0.644f, 0.661f, 0.679f, 0.699f, 0.699f},
};

/** 按转速查该轮需要的摩擦电流，A。表外线性保持。 */
static float ff_frictionCurrent(unsigned wheel, float speedDegS) {
  const float *tab = s_ffCurrent[wheel];
  if (speedDegS <= s_ffSpeed[0])
    return tab[0];
  for (unsigned i = 1U; i < CHASSIS_FF_POINTS; ++i) {
    if (speedDegS <= s_ffSpeed[i]) {
      const float span = s_ffSpeed[i] - s_ffSpeed[i - 1U];
      const float k = (speedDegS - s_ffSpeed[i - 1U]) / span;
      return tab[i - 1U] + (tab[i] - tab[i - 1U]) * k;
    }
  }
  return tab[CHASSIS_FF_POINTS - 1U];
}

/* ============================ 三、派生常量 ============================ */

#define CHASSIS_WHEEL_RADIUS_M ((float)CHASSIS_WHEEL_RADIUS_MM * 0.001f)
#define CHASSIS_HALF_WHEELBASE_M ((float)CHASSIS_HALF_WHEELBASE_MM * 0.001f)
#define CHASSIS_HALF_TRACK_M ((float)CHASSIS_HALF_TRACK_MM * 0.001f)
/** 轮心线速度 m/s -> 轮子转速 deg/s。 */
#define CHASSIS_DEG_PER_MPS (57.2957795f / CHASSIS_WHEEL_RADIUS_M)

/* ============================ 四、电机与 PID ============================ */

/* C620 的 ID 和物理位置不是按顺序装的。本车实测的“相对”关系：
 *   ID1 与 ID2 相对   → 一对对角线，装在正前 / 正后
 *   ID3 与 ID4 相对   → 另一对对角线，装在正右 / 正左
 * 按 A = 正前 = ID1 的约定，得到下面这张表。
 * 镜像是唯一还没定的：如果左移实际往右、自转方向反了，不用改这张表，
 * 改 robot_main.c 里的 APP_SIGN_VY / APP_SIGN_WZ 取反即可。
 *
 * direction 是电机正转和“该轮驱动方向为正”之间的符号，四轮实测都是 +1：
 * 平移时同一对的两个轮子必须反向转，这一点由逆解里的正负号保证，direction 不再额外取反。
 * 填错的后果是正反馈：目标 +100、反馈 -100，电流顶到限幅、轮子反着越转越快。 */
static const motor_dji_config_t s_motorConfig[CHASSIS_WHEEL_COUNT] = {
    /* A 正前，C620 ID 1 */
    {.bus = CAN_1,
     .deviceId = 1U,
     .model = MOTOR_DJI_M3508,
     .direction = 1,
     .reductionRatio = 14.0f,
     .zeroPosition = 0.0f},
    /* B 正右，C620 ID 4 */
    {.bus = CAN_1,
     .deviceId = 4U,
     .model = MOTOR_DJI_M3508,
     .direction = 1,
     .reductionRatio = 14.0f,
     .zeroPosition = 0.0f},
    /* C 正后，C620 ID 2（已换成 14:1，与其他三轮一致） */
    {.bus = CAN_1,
     .deviceId = 2U,
     .model = MOTOR_DJI_M3508,
     .direction = 1,
     .reductionRatio = 14.0f,
     .zeroPosition = 0.0f},
    /* D 正左，C620 ID 3 */
    {.bus = CAN_1,
     .deviceId = 3U,
     .model = MOTOR_DJI_M3508,
     .direction = 1,
     .reductionRatio = 14.0f,
     .zeroPosition = 0.0f},
};

/* 单轮加强系数：乘在电流上限上，1.0 表示不额外补偿。
 * 某台电机偏弱（同目标转速下明显跟不上、或要更大电流才能推得动）时，把这台调大。
 * 2.0 以上只建议短时间排查用：单路电流会明显高于其他轮，车会往一侧偏，电机也更容易热。 */
#define CHASSIS_WHEEL_MAX_BOOST 3.0f
static const float s_wheelBoost[CHASSIS_WHEEL_COUNT] = {
    1.0f, /* A 正前，C620 ID 1 */
    1.0f, /* B 正右，C620 ID 4 */
    1.0f, /* C 正后，C620 ID 2：已和其他轮一致，取消单独增强 */
    1.0f, /* D 正左，C620 ID 3 */
};

/** 该轮允许的电流上限，A。 */
static float chassis_limit(unsigned wheel) {
  return CHASSIS_CURRENT_LIMIT_A * s_wheelBoost[wheel];
}

/* 四轮各自一套 PID 增益，可以独立微调。
 * 四轮带宽不一致会表现为直线走偏、旋转时中心漂移，所以只在某一台确实需要时才单独改。
 * 误差单位 deg/s、输出单位 A。先调 kp 到临界振荡再减半，再加 ki 消稳态误差，kd 一般给 0。 */
typedef struct {
  float kp; /* 比例：误差 deg/s -> 电流 A */
  float ki; /* 积分：消稳态误差 */
  float kd; /* 微分：速度环噪声大，能用就别加 */
} chassis_pid_gains_t;

static const chassis_pid_gains_t s_pidGains[CHASSIS_WHEEL_COUNT] = {
    {.kp = 0.004f, .ki = 0.02f, .kd = 0.0f}, /* A 正前，C620 ID 1 */
    {.kp = 0.004f, .ki = 0.02f, .kd = 0.0f}, /* B 正右，C620 ID 4 */
    {.kp = 0.004f, .ki = 0.02f, .kd = 0.0f}, /* C 正后，C620 ID 2 */
    {.kp = 0.004f, .ki = 0.02f, .kd = 0.0f}, /* D 正左，C620 ID 3 */
};

/* 积分限幅：只留 ±2 A。之前是电流上限的一半（±5 A），大步阶时积分 0.125 s 就顶满，
 * 追上目标后还要花半秒退积分，表现为 20% 超调和慢收敛。 */
#define CHASSIS_INTEGRAL_LIMIT_A 2.0f
/* 误差大于这个值（deg/s）时暂停积分：加速段不积分，接近目标再积分消稳态误差。 */
#define CHASSIS_INTEGRAL_SEPARATION_DEG_S 300.0f

/* 其余配置四轮共用；输出限幅按各轮自己的电流上限在登记时生成。 */
static const pid_config_t s_pidConfigBase = {
    .outputMin = -CHASSIS_CURRENT_LIMIT_A,
    .outputMax = CHASSIS_CURRENT_LIMIT_A,
    .integralLimit = {.enabled = 1, .min = -CHASSIS_INTEGRAL_LIMIT_A, .max = CHASSIS_INTEGRAL_LIMIT_A},
    .integralSeparation = {.enabled = 1, .threshold = CHASSIS_INTEGRAL_SEPARATION_DEG_S},
};

/* 等待反馈时的指示色（A 红 / B 绿 / C 蓝 / D 白）由 robot_main.c 的状态灯负责。 */

/* ============================ 五、内部工具 ============================ */

/** 以 step 为最大步长逼近 target。 */
static float approach(float current, float target, float step) {
  if (target > current)
    return (current + step < target) ? current + step : target;
  if (target < current)
    return (current - step > target) ? current - step : target;
  return target;
}

/** 该 ID 的电调是否在过去一个反馈超时周期内发过帧。 */
static bool wheelFeedbackFresh(uint8_t deviceId) {
  const motor_dji_feedback_t *feedback = &motor_dji_feedback[CAN_1][deviceId];
  return (uint32_t)(os_getTime() - feedback->receivedAtMs) < MOTOR_DJI_FEEDBACK_TIMEOUT_MS;
}

/* ============================ 六、对外接口 ============================ */

void chassis_init(chassis_t *chassis) {
  if (!chassis)
    debug_panic("chassis init null");
  memset(chassis, 0, sizeof(*chassis));

  /* 只启动驱动，不在这里等电调。四台电调谁先上线就在 update 里登记谁，
   * 少一台也照常跑控制循环（只是不出力），补上线后自动恢复，不用复位。 */
  motor_dji_init();
}

bool chassis_isReady(const chassis_t *chassis) {
  return chassis && chassis->readyMask == (unsigned char)((1U << CHASSIS_WHEEL_COUNT) - 1U);
}

/** 把已经能收到反馈、但还没登记的电调补登记上；create 只在反馈新鲜时调用，不会阻塞。 */
static void chassis_registerOnline(chassis_t *chassis) {
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    if (chassis->readyMask & (unsigned char)(1U << i))
      continue;
    if (!wheelFeedbackFresh(s_motorConfig[i].deviceId))
      continue;
    motor_dji_create(&chassis->motor[i], &s_motorConfig[i]);
    /* 每轮一套独立 PID：增益取 s_pidGains 里自己那一行，限幅按本轮的电流上限生成。 */
    const float limit = chassis_limit(i);
    pid_config_t config = s_pidConfigBase;
    config.kp = s_pidGains[i].kp;
    config.ki = s_pidGains[i].ki;
    config.kd = s_pidGains[i].kd;
    config.outputMin = -limit;
    config.outputMax = limit;
    /* 积分限幅保持固定 ±2 A，不跟着电流上限放大，否则大步阶又会顶满。 */
    config.integralLimit.min = -CHASSIS_INTEGRAL_LIMIT_A;
    config.integralLimit.max = CHASSIS_INTEGRAL_LIMIT_A;
    pid_create(&chassis->pid[i], &config);
    chassis->readyMask |= (unsigned char)(1U << i);
  }
}

void chassis_start(chassis_t *chassis) {
  if (!chassis)
    debug_panic("chassis start null");
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    pid_reset(&chassis->pid[i], 0.0f);
    chassis->targetDegS[i] = 0.0f;
    chassis->currentA[i] = 0.0f;
    /* 前馈状态一起清：否则上一次停机时残留的加速度会让重启第一拍就多给电流。 */
    chassis->ffPrevTarget[i] = 0.0f;
    chassis->ffAccel[i] = 0.0f;
    chassis->ffCurrentA[i] = 0.0f;
  }
  chassis->vx = 0.0f;
  chassis->vy = 0.0f;
  chassis->wz = 0.0f;
  chassis->enabled = 1U;
}

void chassis_stop(chassis_t *chassis) {
  if (!chassis)
    debug_panic("chassis stop null");
  chassis->enabled = 0U;
  chassis->vx = 0.0f;
  chassis->vy = 0.0f;
  chassis->wz = 0.0f;
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    pid_reset(&chassis->pid[i], 0.0f);
    chassis->targetDegS[i] = 0.0f;
    chassis->currentA[i] = 0.0f;
    chassis->ffPrevTarget[i] = 0.0f;
    chassis->ffAccel[i] = 0.0f;
    chassis->ffCurrentA[i] = 0.0f;
    if (chassis->readyMask & (unsigned char)(1U << i))
      motor_dji_setCurrent(&chassis->motor[i], 0.0f);
  }
}

/** 轮子布局：
 *   0 = 十字型：四个轮子在正前 / 正后 / 正左 / 正右，轮子沿切向驱动，平移只用一对轮子；
 *   1 = X 型：四个轮子装在 45° 方向（四个角），解算坐标系旋转 45°，平移时四个轮子都参与。
 * 切回十字布局就把它改成 0（对应的可用版本是 git tag cross-working）。 */
#define CHASSIS_LAYOUT_X 1

void chassis_update(chassis_t *chassis, float vx, float vy, float wz, float dt) {
  if (!chassis || !(dt > 0.0f))
    return;

  /* 0. 补齐还没登记的电调；四台没齐就只保持空闲，不出力也不阻塞。 */
  chassis_registerOnline(chassis);
  if (!chassis_isReady(chassis)) {
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
      chassis->targetDegS[i] = 0.0f;
      chassis->currentA[i] = 0.0f;
      chassis->ffPrevTarget[i] = 0.0f;
      chassis->ffAccel[i] = 0.0f;
      chassis->ffCurrentA[i] = 0.0f;
    }
    chassis->vx = 0.0f;
    chassis->vy = 0.0f;
    chassis->wz = 0.0f;
    chassis->feedbackValid = 0U;
    return;
  }

  /* 1. 车体速度斜坡：把摇杆的阶跃变成有限加速度，避免起步打滑、过流。
   *    减速用更大的斜率，松杆和反向时能更快把目标拉到 0。 */
  const float linearAccel = CHASSIS_LINEAR_ACCEL_MPS2 * dt;
  const float linearDecel = CHASSIS_LINEAR_DECEL_MPS2 * dt;
  const float angularAccel = CHASSIS_ANGULAR_ACCEL_RPS2 * dt;
  const float angularDecel = CHASSIS_ANGULAR_DECEL_RPS2 * dt;
  const float tvx = chassis->enabled ? vx : 0.0f;
  const float tvy = chassis->enabled ? vy : 0.0f;
  const float twz = chassis->enabled ? wz : 0.0f;
  chassis->vx = approach(chassis->vx, tvx, fabsf(tvx) < fabsf(chassis->vx) ? linearDecel : linearAccel);
  chassis->vy = approach(chassis->vy, tvy, fabsf(tvy) < fabsf(chassis->vy) ? linearDecel : linearAccel);
  chassis->wz = approach(chassis->wz, twz, fabsf(twz) < fabsf(chassis->wz) ? angularDecel : angularAccel);

  /* 2. 坐标系变换：X 型布局把车体速度旋转 45° 到轮子坐标系。
   *    按“先还原原来的旋转顺序，再把前进后退和左右平移两轴对调”：
   *      axisX = vy , axisY = vx        （两轴对调）
   *      vx' = ( axisX + axisY) / √2    （原来的顺序：先加后减）
   *      vy' = (-axisX + axisY) / √2
   *    代回逆解后 A/C 用 vx'、B/D 用 vy'。 */
  float solveVx = chassis->vx;
  float solveVy = chassis->vy;
#if CHASSIS_LAYOUT_X
  {
    const float c45 = 0.70710678f;
    const float axisX = chassis->vy; /* 对调后的 x 轴 */
    const float axisY = chassis->vx; /* 对调后的 y 轴 */
    solveVx = (axisX + axisY) * c45;
    solveVy = (-axisX + axisY) * c45;
  }
#endif

  /* 3. 逆解：A/C 这一对给出前后（x）速度，B/D 这一对给出左右（y）速度，自转项四轮同号。
   *    X 型布局下这里的 vx/vy 已经是 45° 轮子坐标系里的分量，四个轮子会一起参与平移。 */
  const float frontRear = CHASSIS_HALF_WHEELBASE_M * chassis->wz; /* A/C 的自转力臂 */
  const float leftRight = CHASSIS_HALF_TRACK_M * chassis->wz;     /* B/D 的自转力臂 */
  float wheel[CHASSIS_WHEEL_COUNT];
  wheel[CHASSIS_WHEEL_A] = (solveVx + frontRear) * CHASSIS_DEG_PER_MPS;
  wheel[CHASSIS_WHEEL_C] = (-solveVx + frontRear) * CHASSIS_DEG_PER_MPS;
  wheel[CHASSIS_WHEEL_B] = (solveVy + leftRight) * CHASSIS_DEG_PER_MPS;
  wheel[CHASSIS_WHEEL_D] = (-solveVy + leftRight) * CHASSIS_DEG_PER_MPS;

  /* 4. 等比限幅：任一超限就整体缩放，保持 vx/vy/wz 的比例，车不会跑偏。 */
  float peak = 0.0f;
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    const float magnitude = fabsf(wheel[i]);
    if (magnitude > peak)
      peak = magnitude;
  }
  if (peak > CHASSIS_MAX_WHEEL_DEG_S) {
    const float ratio = CHASSIS_MAX_WHEEL_DEG_S / peak;
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
      wheel[i] *= ratio;
    }
  }

  /* 5. 取四轮反馈。任一失效就按策略决定是否整车停车。 */
  bool valid = true;
  bool wheelValid[CHASSIS_WHEEL_COUNT];
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    float velocity = 0.0f;
    wheelValid[i] = motor_dji_getVelocity_deg_s(&chassis->motor[i], &velocity) != 0;
    if (!wheelValid[i])
      valid = false;
    chassis->velocityDegS[i] = wheelValid[i] ? velocity : 0.0f;
  }
#if CHASSIS_REQUIRE_ALL_WHEELS
  if (!valid) {
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
      wheel[i] = 0.0f;
    }
  }
#else
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    if (!wheelValid[i])
      wheel[i] = 0.0f;
  }
#endif
  chassis->feedbackValid = valid ? 1U : 0U;

  /* 6. 四轮转速闭环 -> 电流。 */
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    const float target = wheel[i];
    const float measurement = chassis->velocityDegS[i];
    chassis->targetDegS[i] = target;

    /* 三种状态：
     *   目标归零但轮子还在转 -> 主动制动（恒定电流，线性减速）
     *   有目标或有残速        -> 正常转速闭环
     *   完全停住              -> 断流滑行，并清掉积分残留
     * 制动用滞回判断：高于 40 deg/s 才进，低于 12 deg/s 才退，
     * 避免静止时编码器噪声在门限附近来回触发，把车抖得嗡嗡响。 */
    const unsigned char brakeBit = (unsigned char)(1U << i);
    const bool standstill = fabsf(target) < 1.0f;
    const float speedAbs = fabsf(measurement);
    if (!standstill) {
      chassis->brakeMask &= (unsigned char)~brakeBit;
    } else if (speedAbs > CHASSIS_BRAKE_ENTER_DEG_S) {
      chassis->brakeMask |= brakeBit;
    } else if (speedAbs < CHASSIS_BRAKE_EXIT_DEG_S) {
      chassis->brakeMask &= (unsigned char)~brakeBit;
    }
    const bool spinning = (chassis->brakeMask & brakeBit) != 0U;
    float current = 0.0f;
    float ff = 0.0f;
    if (chassis->enabled && standstill && spinning) {
      /* 制动电流 = 基准 + 该轮当前转速下的摩擦。四轮实测摩擦差 33%
       * （i_c 0.273~0.363 A），原来四轮一律 2.5 A：摩擦小的轮刹得凶、
       * 摩擦大的轮刹得软，停车瞬间车身会甩一下。按表补齐后四轮减速度一致。 */
      const float brakeDir = (measurement > 0.0f) ? -1.0f : 1.0f;
      float brake = CHASSIS_BRAKE_CURRENT_A;
#if CHASSIS_BRAKE_FRICTION_ENABLE
      brake += ff_frictionCurrent(i, speedAbs);
#endif
      current = brakeDir * brake;
      pid_reset(&chassis->pid[i], 0.0f);
      current = clamp(current, -chassis_limit(i), chassis_limit(i));
    } else if (chassis->enabled && (fabsf(target) > 1.0f || spinning)) {
      /* 前馈：摩擦项按目标转速查表，惯量项用目标的角加速度。
       * 两项都只看目标值，不构成反馈环；它把 PID 积分在起步时该垫的那部分电流提前给出来，
       * 四轮起步/换向才能对齐（实测四轮启动摩擦 0.35~0.88 A，差 2.5 倍）。 */
#if CHASSIS_FF_ENABLE
      {
        const float rawAccel = (target - chassis->ffPrevTarget[i]) / dt;
        const float alpha = dt / (CHASSIS_FF_ACCEL_TAU_S + dt);
        chassis->ffAccel[i] += (rawAccel - chassis->ffAccel[i]) * alpha;
        const float dir = (target >= 0.0f) ? 1.0f : -1.0f;
        ff = dir * ff_frictionCurrent(i, fabsf(target)) + CHASSIS_FF_J_A_PER_DEG_S2 * chassis->ffAccel[i];
      }
#endif
      const float pidOut = pid_step(&chassis->pid[i], target, measurement, dt);
      current = pidOut + ff;
      /* 静止摩擦力补偿（老的手工常量，默认 0，留着做 A/B 对比）。 */
      if (CHASSIS_FRICTION_FF_A > 0.0f) {
        if (target > 1.0f)
          current += CHASSIS_FRICTION_FF_A;
        else if (target < -1.0f)
          current -= CHASSIS_FRICTION_FF_A;
      }
      current = clamp(current, -chassis_limit(i), chassis_limit(i));
    } else {
      pid_reset(&chassis->pid[i], 0.0f);
      chassis->ffAccel[i] = 0.0f;
    }

    chassis->ffCurrentA[i] = ff;
    chassis->ffPrevTarget[i] = target;
    chassis->currentA[i] = current;
    motor_dji_setCurrent(&chassis->motor[i], current);
  }
}

void chassis_getTelemetry(const chassis_t *chassis, chassis_telemetry_t *out) {
  if (!chassis || !out)
    debug_panic("chassis telemetry null");
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    out->targetDegS[i] = chassis->targetDegS[i];
    out->velocityDegS[i] = chassis->velocityDegS[i];
    out->currentA[i] = chassis->currentA[i];
  }
  out->vx = chassis->vx;
  out->vy = chassis->vy;
  out->wz = chassis->wz;
  out->enabled = chassis->enabled != 0U;
  out->feedbackValid = chassis->feedbackValid != 0U;
  out->ready = chassis_isReady(chassis);
  out->readyMask = chassis->readyMask;
}
