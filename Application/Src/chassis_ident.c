#include "chassis_ident.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

#include "algorithm/tools.h"
#include "bsp/usb.h"
#include "core/os.h"
#include "debug/panic.h"

/* ============================ 一、常量 ============================ */

/** 命令行缓冲。ASCII 命令最长也就 "W -3500 -3500 -3500 -3500" 二十几个字节。 */
#define IDENT_LINE_BYTES 96U

/** C620 反馈电流换算：协议 ±16384 对应 ±20 A。 */
#define IDENT_C620_A_PER_LSB (20.0f / 16384.0f)

/** 目标转速上限，deg/s。与 chassis.c 的 CHASSIS_MAX_WHEEL_DEG_S 保持一致（那个宏是模块私有）。 */
#define IDENT_MAX_WHEEL_DEG_S 4000.0f

/* 目标转速的爬升率，deg/s²。
 * 必须爬升而不是直接阶跃：生产 PID 的积分分离门限是 300 deg/s，若一步给到 3000，
 * 误差长期停在 300 以上，积分被冻结在 0，比例项会停在 kp·err = i_c + β·ω 的那个平衡点
 * （3000 的空载等价点约 2570），永远到不了目标。慢慢爬升让误差始终小于门限，
 * 积分正常接管，稳态误差才收敛到 PID 真正的静差。顺带也避免了 10 A 的电流阶跃。 */
#define IDENT_TARGET_SLEW_DEG_S2 6000.0f

/* ============================ 二、状态 ============================ */

static chassis_t *s_chassis;
static bool s_armed;
static chassis_ident_mode_t s_mode;

static float s_targetDegS[CHASSIS_WHEEL_COUNT];
static float s_rampDegS[CHASSIS_WHEEL_COUNT];
static float s_openA[CHASSIS_WHEEL_COUNT];
static float s_bodyVx;
static float s_bodyVy;
static float s_bodyWz;

static uint32_t s_leaseExpireMs;
static bool s_leaseValid;

/** 单轮点动：点哪一轮（0..3），以及该轮的爬升状态（复用 s_rampDegS）。 */
static unsigned s_spotWheel;

static char s_line[IDENT_LINE_BYTES];
static unsigned s_lineLen;
static bool s_lineOverflow;

/* ============================ 三、内部工具 ============================ */

static bool timeReached(uint32_t nowMs, uint32_t deadlineMs) {
  /* 有符号差比较，毫秒计数回绕安全。 */
  return (int32_t)(nowMs - deadlineMs) >= 0;
}

/** 四轮全部断流并复位 PID。不改变使能状态。 */
static void wheelsStop(void) {
  if (!s_chassis)
    return;
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    pid_reset(&s_chassis->pid[i], 0.0f);
    s_chassis->targetDegS[i] = 0.0f;
    s_chassis->currentA[i] = 0.0f;
    if (s_chassis->readyMask & (unsigned char)(1U << i))
      motor_dji_setCurrent(&s_chassis->motor[i], 0.0f);
  }
}

/** 回到 IDLE：断流、清目标，但保持 ARM（上位机可以直接继续发指令）。 */
static void gotoIdle(void) {
  s_mode = CHASSIS_IDENT_MODE_IDLE;
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    s_targetDegS[i] = 0.0f;
    s_rampDegS[i] = 0.0f;
    s_openA[i] = 0.0f;
  }
  s_bodyVx = 0.0f;
  s_bodyVy = 0.0f;
  s_bodyWz = 0.0f;
  wheelsStop();
}

/** 彻底退出：断流 + 撤销使能，控制权交还遥控链路。 */
static void disarm(void) {
  gotoIdle();
  s_armed = false;
  s_leaseValid = false;
  if (s_chassis)
    chassis_stop(s_chassis);
}

/* 简易十进制浮点解析：只认 [+-]数字[.数字]，不依赖 strtof（Microlib 下不保证存在）。
 * 成功返回解析后的指针，失败返回 NULL。 */
static const char *parseFloat(const char *p, float *out) {
  while (*p == ' ' || *p == ',' || *p == '\t')
    ++p;
  bool negative = false;
  if (*p == '+' || *p == '-') {
    negative = (*p == '-');
    ++p;
  }
  bool any = false;
  float value = 0.0f;
  while (*p >= '0' && *p <= '9') {
    value = value * 10.0f + (float)(*p - '0');
    ++p;
    any = true;
  }
  if (*p == '.') {
    ++p;
    float scale = 0.1f;
    while (*p >= '0' && *p <= '9') {
      value += (float)(*p - '0') * scale;
      scale *= 0.1f;
      ++p;
      any = true;
    }
  }
  if (!any)
    return NULL;
  *out = negative ? -value : value;
  return p;
}

/** 连续解析 want 个浮点，全部成功才返回 true。 */
static bool parseFloats(const char *p, float *out, unsigned want) {
  for (unsigned i = 0; i < want; ++i) {
    p = parseFloat(p, &out[i]);
    if (!p)
      return false;
  }
  return true;
}

/** 跳过前导空白，返回第一个词。 */
static const char *skipSpace(const char *p) {
  while (*p == ' ' || *p == '\t')
    ++p;
  return p;
}

/* ============================ 四、命令处理 ============================ */

static void handleLine(char *line) {
  /* 去掉行尾的空格与回车。 */
  unsigned n = (unsigned)strlen(line);
  while (n > 0U && (line[n - 1U] == '\r' || line[n - 1U] == ' ' || line[n - 1U] == '\t'))
    line[--n] = '\0';
  const char *p = skipSpace(line);
  if (*p == '\0')
    return;

  float arg[CHASSIS_WHEEL_COUNT];

  if (strcmp(p, "ARM") == 0) {
    if (!s_chassis || !chassis_isReady(s_chassis)) {
      /* 电调不齐：不接受 ARM，保持遥控模式，避免上位机以为已经接管。 */
      return;
    }
    s_armed = true;
    chassis_start(s_chassis);
    gotoIdle();
    s_leaseExpireMs = os_getTime() + CHASSIS_IDENT_LEASE_MS;
    s_leaseValid = true;
    return;
  }

  if (strcmp(p, "DIS") == 0) {
    disarm();
    return;
  }

  /* 以下命令都要求已 ARM，否则忽略（防止误发的单条指令把车带起来）。 */
  const char code = *p;
  const char *rest = skipSpace(p + 1);

  /* 单轮点动：不要求四轮齐全（正是用来在缺电调时确认轮位），只看目标轮自己有没有反馈。 */
  if (code == 'O' && s_chassis) {
    float args[2];
    if (!parseFloats(rest, args, 2U))
      return;
    const int index = (int)args[0];
    if (index < 1 || index > (int)CHASSIS_WHEEL_COUNT)
      return;
    const unsigned wheel = (unsigned)(index - 1);
    float check = 0.0f;
    if (motor_dji_getVelocity_deg_s(&s_chassis->motor[wheel], &check) == 0)
      return; /* 该轮没有反馈：不接受，免得上位机以为它在转 */

    if (!s_armed || s_mode != CHASSIS_IDENT_MODE_SPOT || s_spotWheel != wheel) {
      /* 换轮或刚进模式：爬升状态从头开始，避免上一轮的转速带过来。 */
      for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i)
        s_rampDegS[i] = 0.0f;
    }
    s_armed = true;
    s_spotWheel = wheel;
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
      s_targetDegS[i] = (i == wheel)
                            ? clamp(args[1], -CHASSIS_IDENT_SPOT_MAX_DEG_S,
                                    CHASSIS_IDENT_SPOT_MAX_DEG_S)
                            : 0.0f;
      s_openA[i] = 0.0f;
    }
    s_bodyVx = 0.0f;
    s_bodyVy = 0.0f;
    s_bodyWz = 0.0f;
    s_mode = CHASSIS_IDENT_MODE_SPOT;
    s_leaseExpireMs = os_getTime() + CHASSIS_IDENT_LEASE_MS;
    s_leaseValid = true;
    return;
  }

  if (!s_armed || !s_chassis)
    return;

  if (code == 'W' && parseFloats(rest, arg, CHASSIS_WHEEL_COUNT)) {
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
      s_targetDegS[i] = clamp(arg[i], -IDENT_MAX_WHEEL_DEG_S, IDENT_MAX_WHEEL_DEG_S);
      s_openA[i] = 0.0f;
    }
    s_mode = CHASSIS_IDENT_MODE_WHEEL;
  } else if (code == 'I' && parseFloats(rest, arg, CHASSIS_WHEEL_COUNT)) {
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
      s_openA[i] = clamp(arg[i], -CHASSIS_IDENT_MAX_CURRENT_A, CHASSIS_IDENT_MAX_CURRENT_A);
      s_targetDegS[i] = 0.0f;
      s_rampDegS[i] = 0.0f;
    }
    s_mode = CHASSIS_IDENT_MODE_CURRENT;
  } else if (code == 'V' && parseFloats(rest, arg, 3U)) {
    s_bodyVx = arg[0];
    s_bodyVy = arg[1];
    s_bodyWz = arg[2];
    s_mode = CHASSIS_IDENT_MODE_BODY;
  } else if (code == 'Z') {
    gotoIdle();
    s_mode = CHASSIS_IDENT_MODE_COAST;
  } else {
    /* 不认识或参数不够：不续期死手开关。 */
    return;
  }

  s_leaseExpireMs = os_getTime() + CHASSIS_IDENT_LEASE_MS;
  s_leaseValid = true;
}

/** 从 USB 环形缓冲取出所有完整行并逐条执行。 */
static void drainUsb(void) {
  uint8_t chunk[64];
  size_t got = usb_read(chunk, sizeof(chunk));
  for (size_t i = 0; i < got; ++i) {
    const char c = (char)chunk[i];
    if (c == '\n') {
      if (s_lineOverflow) {
        s_lineOverflow = false;
      } else {
        s_line[s_lineLen] = '\0';
        handleLine(s_line);
      }
      s_lineLen = 0U;
      continue;
    }
    if (s_lineLen + 1U < IDENT_LINE_BYTES)
      s_line[s_lineLen++] = c;
    else
      s_lineOverflow = true;
  }
}

/* ============================ 五、控制 ============================ */

/** 取四轮反馈速度，任一失效返回 false。 */
static bool readVelocities(chassis_t *chassis) {
  bool valid = true;
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    float velocity = 0.0f;
    if (motor_dji_getVelocity_deg_s(&chassis->motor[i], &velocity) == 0) {
      valid = false;
      velocity = 0.0f;
    }
    chassis->velocityDegS[i] = velocity;
  }
  chassis->feedbackValid = valid ? 1U : 0U;
  return valid;
}

/** 把四轮电流写进对象并下发。 */
static void applyCurrent(chassis_t *chassis, const float current[CHASSIS_WHEEL_COUNT]) {
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    chassis->currentA[i] = current[i];
    motor_dji_setCurrent(&chassis->motor[i], current[i]);
  }
}

static void controlUpdate(chassis_t *chassis, float dt) {
  if (!(dt > 0.0f))
    return;

  /* 车体阶跃交给生产链路，它自己会读写 telemetry 字段。 */
  if (s_mode == CHASSIS_IDENT_MODE_BODY) {
    chassis_update(chassis, s_bodyVx, s_bodyVy, s_bodyWz, dt);
    return;
  }

  const bool valid = readVelocities(chassis);
  float current[CHASSIS_WHEEL_COUNT];

  if (s_mode == CHASSIS_IDENT_MODE_WHEEL) {
    const float slew = IDENT_TARGET_SLEW_DEG_S2 * dt;
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
      float delta = s_targetDegS[i] - s_rampDegS[i];
      if (delta > slew)
        delta = slew;
      else if (delta < -slew)
        delta = -slew;
      if (valid)
        s_rampDegS[i] += delta;
      chassis->targetDegS[i] = s_rampDegS[i];
      if (!valid) {
        pid_reset(&chassis->pid[i], 0.0f);
        current[i] = 0.0f;
        continue;
      }
      float out = pid_step(&chassis->pid[i], s_rampDegS[i], chassis->velocityDegS[i], dt);
      current[i] = clamp(out, -CHASSIS_IDENT_MAX_CURRENT_A, CHASSIS_IDENT_MAX_CURRENT_A);
    }
  } else if (s_mode == CHASSIS_IDENT_MODE_SPOT) {
    /* 只驱动 s_spotWheel，其余三轮恒 0 A 且 PID 复位。电流上限压到 3 A：
     * 600 deg/s 空载只要 0.4 A，压这么低是为了万一轮子被卡住也别硬顶。 */
    const float slew = IDENT_TARGET_SLEW_DEG_S2 * dt;
    const float spotLimit = 3.0f;
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
      if (i != s_spotWheel) {
        pid_reset(&chassis->pid[i], 0.0f);
        chassis->targetDegS[i] = 0.0f;
        chassis->currentA[i] = 0.0f;
        current[i] = 0.0f;
        continue;
      }
      float velocity = 0.0f;
      const bool ok = motor_dji_getVelocity_deg_s(&chassis->motor[i], &velocity) != 0;
      chassis->velocityDegS[i] = ok ? velocity : 0.0f;
      float delta = s_targetDegS[i] - s_rampDegS[i];
      if (delta > slew)
        delta = slew;
      else if (delta < -slew)
        delta = -slew;
      if (!ok) {
        pid_reset(&chassis->pid[i], 0.0f);
        chassis->targetDegS[i] = 0.0f;
        current[i] = 0.0f;
        continue;
      }
      s_rampDegS[i] += delta;
      chassis->targetDegS[i] = s_rampDegS[i];
      const float out = pid_step(&chassis->pid[i], s_rampDegS[i], chassis->velocityDegS[i], dt);
      current[i] = clamp(out, -spotLimit, spotLimit);
    }
  } else if (s_mode == CHASSIS_IDENT_MODE_CURRENT) {
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
      /* 开环段每周期清积分，切回闭环时不会带上一段的历史。 */
      pid_reset(&chassis->pid[i], 0.0f);
      chassis->targetDegS[i] = 0.0f;
      current[i] = valid ? s_openA[i] : 0.0f;
    }
  } else {
    /* IDLE / COAST：恒 0 A。 */
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
      pid_reset(&chassis->pid[i], 0.0f);
      chassis->targetDegS[i] = 0.0f;
      current[i] = 0.0f;
    }
  }

  applyCurrent(chassis, current);
}

/* ============================ 六、对外接口 ============================ */

void chassis_ident_init(chassis_t *chassis) {
  if (!chassis)
    debug_panic("chassis ident init null");
  s_chassis = chassis;
  s_armed = false;
  s_mode = CHASSIS_IDENT_MODE_NORMAL;
  s_lineLen = 0U;
  s_lineOverflow = false;
  s_leaseValid = false;
  gotoIdle();
}

bool chassis_ident_isActive(void) { return s_armed; }

chassis_ident_mode_t chassis_ident_mode(void) { return s_mode; }

float chassis_ident_feedbackCurrent(unsigned wheel) {
  if (!s_chassis || wheel >= CHASSIS_WHEEL_COUNT)
    return 0.0f;
  if (!(s_chassis->readyMask & (unsigned char)(1U << wheel)))
    return 0.0f;
  return (float)s_chassis->motor[wheel].feedback->current * IDENT_C620_A_PER_LSB;
}

unsigned chassis_ident_spotWheel(void) { return s_spotWheel; }

void chassis_ident_poll(chassis_t *chassis, float dt, const float sticks[3], bool remoteOnline) {
  if (!chassis || !s_chassis)
    return;

  drainUsb();
  if (!s_armed)
    return;

  /* 急停：遥控在线时摇杆一偏离中位就撤。遥控离线不算，台架试验时接收机可能是关的。 */
  if (remoteOnline && sticks) {
    for (unsigned i = 0; i < 3U; ++i) {
      if (sticks[i] > CHASSIS_IDENT_ESTOP_STICK || sticks[i] < -CHASSIS_IDENT_ESTOP_STICK) {
        disarm();
        return;
      }
    }
  }

  /* 死手开关：上位机不刷新就断流。 */
  if (s_leaseValid && timeReached(os_getTime(), s_leaseExpireMs)) {
    s_leaseValid = false;
    gotoIdle();
    return;
  }

  /* 单轮点动允许四轮不齐；其它模式缺一台就不出力。 */
  if (s_mode != CHASSIS_IDENT_MODE_SPOT && !chassis_isReady(chassis)) {
    gotoIdle();
    return;
  }

  controlUpdate(chassis, dt);
}
