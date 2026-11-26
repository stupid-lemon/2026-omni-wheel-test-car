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

/** 单轮转速上限，deg/s。这是保护值，不是性能指标；由它决定整车最高速度。 */
#define CHASSIS_MAX_WHEEL_DEG_S 2000.0f
/** 单轮电流上限，A。1 A 只够空转，带不动整车；方向确认后改到 3 A 起步。 */
#define CHASSIS_CURRENT_LIMIT_A 3.0f
/** 车体线加速度上限，m/s^2。地面打滑就往下调。 */
#define CHASSIS_LINEAR_ACCEL_MPS2 3.0f
/** 车体角加速度上限，rad/s^2。 */
#define CHASSIS_ANGULAR_ACCEL_RPS2 8.0f
/** 静止摩擦力补偿，A。0 表示关闭；低速爬不动时给 0.2~0.4，别太大否则会蠕动。 */
#define CHASSIS_FRICTION_FF_A 0.0f
/** 1 = 四轮反馈缺一个就整车停车；0 = 缺的轮子输出 0，其余照常（只用于缺件调试）。 */
#define CHASSIS_REQUIRE_ALL_WHEELS 1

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
     .reductionRatio = 19.0f,
     .zeroPosition = 0.0f},
    /* B 正右，C620 ID 4 */
    {.bus = CAN_1,
     .deviceId = 4U,
     .model = MOTOR_DJI_M3508,
     .direction = 1,
     .reductionRatio = 19.0f,
     .zeroPosition = 0.0f},
    /* C 正后，C620 ID 2 */
    {.bus = CAN_1,
     .deviceId = 2U,
     .model = MOTOR_DJI_M3508,
     .direction = 1,
     .reductionRatio = 19.0f,
     .zeroPosition = 0.0f},
    /* D 正左，C620 ID 3 */
    {.bus = CAN_1,
     .deviceId = 3U,
     .model = MOTOR_DJI_M3508,
     .direction = 1,
     .reductionRatio = 19.0f,
     .zeroPosition = 0.0f},
};

/* 单轮加强系数：乘在电流上限上，1.0 表示不额外补偿。
 * 某台电机偏弱（同目标转速下明显跟不上、或要更大电流才能推得动）时，把这台调大。
 * 2.0 以上只建议短时间排查用：单路电流会明显高于其他轮，车会往一侧偏，电机也更容易热。 */
#define CHASSIS_WHEEL_MAX_BOOST 3.0f
static const float s_wheelBoost[CHASSIS_WHEEL_COUNT] = {
    1.0f, /* A 正前，C620 ID 1 */
    1.0f, /* B 正右，C620 ID 4 */
    2.5f, /* C 正后，C620 ID 2：明显偏慢，再加大（3 A × 2.5 = 7.5 A） */
    1.0f, /* D 正左，C620 ID 3 */
};

/** 该轮允许的电流上限，A。 */
static float chassis_limit(unsigned wheel) {
  return CHASSIS_CURRENT_LIMIT_A * s_wheelBoost[wheel];
}

/* 四轮共用同一套参数：带宽不一致会表现为直线走偏、旋转时中心漂移。
 * 误差单位 deg/s、输出单位 A。先调 kp 到临界振荡再减半，再加 ki 消稳态误差。 */
static const pid_config_t s_pidConfig = {
    .kp = 0.003f,
    .ki = 0.02f,
    .kd = 0.0f,
    .outputMin = -CHASSIS_CURRENT_LIMIT_A,
    .outputMax = CHASSIS_CURRENT_LIMIT_A,
    .integralLimit = {.enabled = 1, .min = -CHASSIS_CURRENT_LIMIT_A, .max = CHASSIS_CURRENT_LIMIT_A},
    /* 误差大于 200 deg/s（堵转、刚起步）时暂停积分，避免轮子被压住时积分打满，
     * 松杆后还留着一身电流顶着电机。 */
    .integralSeparation = {.enabled = 1, .threshold = 200.0f},
    .derivativeOnMeasurement = {.enabled = 0},
    .derivativeFilter = {.enabled = 0, .tau = 0.0f},
    .deadband = {.enabled = 0, .threshold = 0.0f},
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
    /* 每轮的 PID 单独建一份，输出/积分上限按该轮的加强系数放大。 */
    pid_config_t config = s_pidConfig;
    config.outputMin = -chassis_limit(i);
    config.outputMax = chassis_limit(i);
    config.integralLimit.min = -chassis_limit(i);
    config.integralLimit.max = chassis_limit(i);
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
    if (chassis->readyMask & (unsigned char)(1U << i))
      motor_dji_setCurrent(&chassis->motor[i], 0.0f);
  }
}

void chassis_update(chassis_t *chassis, float vx, float vy, float wz, float dt) {
  if (!chassis || !(dt > 0.0f))
    return;

  /* 0. 补齐还没登记的电调；四台没齐就只保持空闲，不出力也不阻塞。 */
  chassis_registerOnline(chassis);
  if (!chassis_isReady(chassis)) {
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
      chassis->targetDegS[i] = 0.0f;
      chassis->currentA[i] = 0.0f;
    }
    chassis->vx = 0.0f;
    chassis->vy = 0.0f;
    chassis->wz = 0.0f;
    chassis->feedbackValid = 0U;
    return;
  }

  /* 1. 车体速度斜坡：把摇杆的阶跃变成有限加速度，避免起步打滑、过流。 */
  const float linearStep = CHASSIS_LINEAR_ACCEL_MPS2 * dt;
  const float angularStep = CHASSIS_ANGULAR_ACCEL_RPS2 * dt;
  const float tvx = chassis->enabled ? vx : 0.0f;
  const float tvy = chassis->enabled ? vy : 0.0f;
  const float twz = chassis->enabled ? wz : 0.0f;
  chassis->vx = approach(chassis->vx, tvx, linearStep);
  chassis->vy = approach(chassis->vy, tvy, linearStep);
  chassis->wz = approach(chassis->wz, twz, angularStep);

  /* 2. 十字全向轮逆解：A/C 这一对给出前后（x）速度，B/D 这一对给出左右（y）速度，
   *    自转项四轮同号。注意这只是“名字”的定义，轮子和符号与实测一致，改动不影响行为。 */
  const float frontRear = CHASSIS_HALF_WHEELBASE_M * chassis->wz; /* A/C 的自转力臂 */
  const float leftRight = CHASSIS_HALF_TRACK_M * chassis->wz;     /* B/D 的自转力臂 */
  float wheel[CHASSIS_WHEEL_COUNT];
  wheel[CHASSIS_WHEEL_A] = (chassis->vx + frontRear) * CHASSIS_DEG_PER_MPS;
  wheel[CHASSIS_WHEEL_C] = (-chassis->vx + frontRear) * CHASSIS_DEG_PER_MPS;
  wheel[CHASSIS_WHEEL_B] = (chassis->vy + leftRight) * CHASSIS_DEG_PER_MPS;
  wheel[CHASSIS_WHEEL_D] = (-chassis->vy + leftRight) * CHASSIS_DEG_PER_MPS;

  /* 3. 等比限幅：任一超限就整体缩放，保持 vx/vy/wz 的比例，车不会跑偏。 */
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

  /* 4. 取四轮反馈。任一失效就按策略决定是否整车停车。 */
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

  /* 5. 四轮转速闭环 -> 电流。 */
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    const float target = wheel[i];
    const float measurement = chassis->velocityDegS[i];
    chassis->targetDegS[i] = target;

    /* 目标为零且轮子确实停住时直接断电滑行：否则积分会一直留着残余电流顶住电机，
     * 表现成“松杆后轮子还在使劲”或“推杆反而更推不动”。 */
    float current = 0.0f;
    if (chassis->enabled && (fabsf(target) > 1.0f || fabsf(measurement) > 5.0f)) {
      current = pid_step(&chassis->pid[i], target, measurement, dt);
      /* 静止摩擦力补偿：低速段给一点固定电流，方向跟随目标。 */
      if (CHASSIS_FRICTION_FF_A > 0.0f) {
        if (target > 1.0f)
          current += CHASSIS_FRICTION_FF_A;
        else if (target < -1.0f)
          current -= CHASSIS_FRICTION_FF_A;
      }
      current = clamp(current, -chassis_limit(i), chassis_limit(i));
    } else {
      pid_reset(&chassis->pid[i], 0.0f);
    }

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
