#include "robot_main.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "bsp/usb.h"
#include "chassis.h"
#include "core/os.h"
#include "core/watchdog.h"
#include "device/led.h"
#include "remote/sbus.h"

/* ============================ 一、遥控映射 ============================ */
/* 实测这台 T8FB：SBUS CH2 对应前后（vx），CH1 对应左右（vy），CH4 对应转向（wz）。
 * 这只是名字，和摇杆/轮子的实际对应关系与上一版一致，没有改行为。 */

/* 摇杆方向反了就改这里，不用动解算。
 * VX/VY 都取 -1 是这台 T8FB 实测出来的符号：两路摇杆的正方向和车体 x/y 正方向相反。 */
#define APP_SIGN_VX -1.0f
#define APP_SIGN_VY -1.0f
#define APP_SIGN_WZ 1.0f

/* ============================ 二、手感与周期 ============================ */

/** 满舵对应的车体速度。真正的保护在 chassis.c 的轮速上限，这里只调手感。 */
#define APP_MAX_LINEAR_MPS 4.0f
/** 满舵角速度；原 22 rad/s（单轮约 3530 deg/s）实测"转得太快、有冲感"，
 *  降到 12 rad/s ≈ 1.9 转/秒，单轮约 1930 deg/s。 */
#define APP_MAX_ANGULAR_RPS 12.0f
/** 转向摇杆曲线：三次项权重。0=线性，1=纯三次。0.55 让小舵更细腻、满舵不缩水。 */
#define APP_TURN_EXPO 0.55f
/** 前进偏航微调，rad/s per (m/s)：补偿机械性右偏，只随前进速度生效、停车不转。
 *  符号：wz>0 = 左转（四轮同向正转，力矩 τ_z>0 逆时针），所以右偏要给负值。
 *  -0.02 对应 1 m/s 时每秒纠正约 1.15°；实测 3 m 偏 20 cm 约 3.8°，先给这个量级再微调。 */
#define APP_YAW_TRIM_PER_MPS (-0.02f)
/** 摇杆死区。 */
#define APP_DEADBAND 0.05f
/** 使能前要求三路摇杆回中的阈值，略大于死区，防止上电窜车。 */
#define APP_ARM_THRESHOLD 0.10f
/** 控制周期，ms；须明显小于 MOTOR_DJI_COMMAND_TIMEOUT_MS(20 ms)。 */
#define APP_CONTROL_PERIOD_MS 2U
#define APP_CONTROL_PERIOD_S ((float)APP_CONTROL_PERIOD_MS / 1000.0f)
/** 遥测分频：2 ms × 10 = 50 Hz。 */
#define APP_TELEMETRY_DIVIDER 10U
#define APP_TELEMETRY_CHANNELS 16U
/** 缺电调时状态灯的闪烁半周期，ms。 */
#define APP_LAMP_BLINK_MS 250U

/* ============================ 三、状态与对象 ============================ */

/* 调试器可直接观察这两个全局量。 */
chassis_t g_chassis;
chassis_telemetry_t g_chassisTelemetry;

static remote_sbus_t s_receiver;

/** 状态灯：只在颜色/亮度变化时写一次 PWM。 */
typedef struct {
  uint8_t r, g, b;
  float level;
} lamp_color_t;

static lamp_color_t s_lamp;
static bool s_lampValid;

static void lamp_write(uint8_t r, uint8_t g, uint8_t b, float level) {
  if (s_lampValid && s_lamp.r == r && s_lamp.g == g && s_lamp.b == b && s_lamp.level == level)
    return;
  s_lamp.r = r;
  s_lamp.g = g;
  s_lamp.b = b;
  s_lamp.level = level;
  s_lampValid = true;
  led_setColor(r, g, b, level);
}

/** 死区内为 0，死区外把剩余行程拉伸到 [-1, 1]。 */
static float stick_unit(float channel) {
  if (channel > APP_DEADBAND)
    return (channel - APP_DEADBAND) / (1.0f - APP_DEADBAND);
  if (channel < -APP_DEADBAND)
    return (channel + APP_DEADBAND) / (1.0f - APP_DEADBAND);
  return 0.0f;
}

/** 三次曲线：小幅更细腻、大幅仍到满量程。expo=0 线性，expo=1 纯三次。 */
static float stick_shape(float unit, float expo) {
  return unit * (1.0f - expo) + expo * unit * unit * unit;
}

/** 三路摇杆是否都在使能阈值内。 */
static bool sticks_centered(const float raw[3]) {
  for (unsigned i = 0; i < 3U; ++i) {
    if (raw[i] > APP_ARM_THRESHOLD || raw[i] < -APP_ARM_THRESHOLD)
      return false;
  }
  return true;
}

/** 按 JustFloat 帧发送 16 路遥测：USB CDC 接电脑，VOFA+ 选串口即可。 */
static void telemetry_send(const float raw[3]) {
  float values[APP_TELEMETRY_CHANNELS];
  values[0] = raw[0];
  values[1] = raw[1];
  values[2] = raw[2];
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    values[3U + i] = g_chassisTelemetry.targetDegS[i];
    values[7U + i] = g_chassisTelemetry.velocityDegS[i];
    values[11U + i] = g_chassisTelemetry.currentA[i];
  }
  values[15] = g_chassisTelemetry.feedbackValid ? 1.0f : 0.0f;

  uint8_t frame[APP_TELEMETRY_CHANNELS * 4U + 4U];
  for (unsigned i = 0; i < APP_TELEMETRY_CHANNELS; ++i) {
    memcpy(&frame[i * 4U], &values[i], sizeof(float));
  }
  frame[APP_TELEMETRY_CHANNELS * 4U + 0U] = 0x00U;
  frame[APP_TELEMETRY_CHANNELS * 4U + 1U] = 0x00U;
  frame[APP_TELEMETRY_CHANNELS * 4U + 2U] = 0x80U;
  frame[APP_TELEMETRY_CHANNELS * 4U + 3U] = 0x7FU;
  (void)usb_write(frame, sizeof(frame));
}

/* ============================ 四、控制任务 ============================ */

static void chassis_task(void *argument) {
  (void)argument;

  remote_sbus_create(&s_receiver, UART_DBUS);

  /* 不会阻塞：缺电调时循环照常跑，只是不出力；补上线后自动恢复。 */
  chassis_init(&g_chassis);

  bool running = false;
  unsigned telemetryTick = 0U;
  uint32_t next = os_getTime();

  for (;;) {
    next += APP_CONTROL_PERIOD_MS;

    remote_sbus_update(&s_receiver);
    const bool online = IS_ONLINE(s_receiver) != 0;

    float raw[3] = {0.0f, 0.0f, 0.0f};
    if (online) {
      raw[0] = s_receiver.channel1; /* 左右（vy） */
      raw[1] = s_receiver.channel2; /* 前后（vx） */
      raw[2] = s_receiver.channel4; /* 转向（wz） */
    }

    /* 四轮齐、遥控在线、摇杆回中才使能；离线或掉轮立即撤销输出。 */
    if (!running && online && chassis_isReady(&g_chassis)) {
      if (sticks_centered(raw)) {
        chassis_start(&g_chassis);
        running = true;
      }
    } else if (running && !online) {
      chassis_stop(&g_chassis);
      running = false;
    }

    float vx = 0.0f;
    float vy = 0.0f;
    float wz = 0.0f;
    if (running) {
      vx = stick_unit(raw[1]) * APP_MAX_LINEAR_MPS * APP_SIGN_VX;
      vy = stick_unit(raw[0]) * APP_MAX_LINEAR_MPS * APP_SIGN_VY;
      wz = stick_shape(stick_unit(raw[2]), APP_TURN_EXPO) * APP_MAX_ANGULAR_RPS * APP_SIGN_WZ;
      /* 机械性航向偏置：只跟前进速度成比例，静止不会自己转。 */
      wz += APP_YAW_TRIM_PER_MPS * vx;
    }

    chassis_update(&g_chassis, vx, vy, wz, APP_CONTROL_PERIOD_S);
    chassis_getTelemetry(&g_chassis, &g_chassisTelemetry);

    /* 状态灯：蓝=遥控离线，彩色闪烁=在等某台电调，黄=等摇杆回中，红=反馈不全，绿=可跑。 */
    if (!online) {
      lamp_write(0U, 0U, 255U, 0.25f);
    } else if (!g_chassisTelemetry.ready) {
      static const uint8_t waitColor[CHASSIS_WHEEL_COUNT][3] = {
          {255U, 0U, 0U},   /* A 正前 */
          {0U, 255U, 0U},   /* B 正右 */
          {0U, 0U, 255U},   /* C 正后 */
          {255U, 255U, 255U} /* D 正左 */
      };
      unsigned missing = 0U;
      while (missing + 1U < CHASSIS_WHEEL_COUNT && (g_chassisTelemetry.readyMask & (1U << missing)))
        ++missing;
      const bool blinkOn = ((os_getTime() / APP_LAMP_BLINK_MS) & 1U) != 0U;
      lamp_write(waitColor[missing][0], waitColor[missing][1], waitColor[missing][2], blinkOn ? 0.2f : 0.0f);
    } else if (!running) {
      lamp_write(255U, 180U, 0U, 0.25f);
    } else if (!g_chassisTelemetry.feedbackValid) {
      lamp_write(255U, 0U, 0U, 0.25f);
    } else {
      lamp_write(0U, 255U, 0U, 0.25f);
    }

    if (++telemetryTick >= APP_TELEMETRY_DIVIDER) {
      telemetryTick = 0U;
      telemetry_send(raw);
    }

    os_delayUntil(next);
  }
}

void robot_main(void *args) {
  (void)args;
  /* 栈大小单位为 32 位字。 */
  os_createTask("chassis", chassis_task, NULL, 1024U, OS_PRIORITY_NORMAL);
  for (;;) {
    os_delay(1000);
  }
}
