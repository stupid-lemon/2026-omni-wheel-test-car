#include "robot_main.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "bsp/usb.h"
#include "chassis.h"
#include "chassis_ident.h"
#include "core/dwt.h"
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
/** 满舵角速度；22 rad/s 时单轮约 3530 deg/s，正好是 14:1 电机的物理上限。 */
#define APP_MAX_ANGULAR_RPS 22.0f
/** 摇杆死区。 */
#define APP_DEADBAND 0.05f
/** 使能前要求三路摇杆回中的阈值，略大于死区，防止上电窜车。 */
#define APP_ARM_THRESHOLD 0.10f
/** 控制周期，ms；须明显小于 MOTOR_DJI_COMMAND_TIMEOUT_MS(20 ms)。 */
#define APP_CONTROL_PERIOD_MS 2U
#define APP_CONTROL_PERIOD_S ((float)APP_CONTROL_PERIOD_MS / 1000.0f)
/** 遥控模式的回传分频：2 ms × 10 = 50 Hz（辨识模式不分频，500 Hz）。 */
#define APP_TELEMETRY_DIVIDER 10U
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

/** 死区内为 0，死区外把剩余行程线性拉伸到满量程。 */
static float stick_axis(float channel, float fullScale) {
  if (channel > APP_DEADBAND)
    return (channel - APP_DEADBAND) / (1.0f - APP_DEADBAND) * fullScale;
  if (channel < -APP_DEADBAND)
    return (channel + APP_DEADBAND) / (1.0f - APP_DEADBAND) * fullScale;
  return 0.0f;
}

/** 三路摇杆是否都在使能阈值内。 */
static bool sticks_centered(const float raw[3]) {
  for (unsigned i = 0; i < 3U; ++i) {
    if (raw[i] > APP_ARM_THRESHOLD || raw[i] < -APP_ARM_THRESHOLD)
      return false;
  }
  return true;
}

/**
 * 回传帧：A5 5A + 15 个 float32（小端）+ 1 字节异或校验 = 63 字节，正好一个 USB 全速包。
 *
 * 通道：0 t_ms  1 t_us余  2..5 四轮实测速度  6..9 四轮命令电流
 *       10..13 四轮反馈电流  14 模式码
 *
 * 时基取 dwt_getUs()：1 ms 的 tick 分辨率对"2 ms 采样间隔求导"来说太粗（±25%），
 * 这里把毫秒和毫秒内微秒分成两路发，上位机拼回来就是微秒级时间戳。
 */
static void telemetry_send(void) {
  float values[CHASSIS_IDENT_TELEMETRY_CHANNELS];
  const uint64_t us = dwt_getUs();
  values[0] = (float)(us / 1000U);
  values[1] = (float)(us % 1000U);
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    values[2U + i] = g_chassisTelemetry.velocityDegS[i];
    values[6U + i] = g_chassisTelemetry.currentA[i];
    values[10U + i] = g_chassisTelemetry.feedbackCurrentA[i];
    values[14U + i] = g_chassisTelemetry.targetDegS[i];
  }
  values[18] = (float)(unsigned)chassis_ident_mode();

  uint8_t frame[CHASSIS_IDENT_FRAME_BYTES];
  frame[0] = 0xA5U;
  frame[1] = 0x5AU;
  memcpy(&frame[2], values, sizeof(values));
  uint8_t checksum = 0U;
  for (unsigned i = 0; i < sizeof(values); ++i) {
    checksum ^= frame[2U + i];
  }
  frame[CHASSIS_IDENT_FRAME_BYTES - 1U] = checksum;
  (void)usb_write(frame, sizeof(frame));
}

/* ============================ 四、控制任务 ============================ */

static void chassis_task(void *argument) {
  (void)argument;

  remote_sbus_create(&s_receiver, UART_DBUS);

  /* 不会阻塞：缺电调时循环照常跑，只是不出力；补上线后自动恢复。 */
  chassis_init(&g_chassis);
  chassis_ident_init(&g_chassis);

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

    /* 辨识模式绕过 chassis_update，所以这里自己补齐还没登记的电调。 */
    (void)chassis_poll(&g_chassis);

    /* 解析上位机命令、急停、死手开关；ARM 后由它直接驱动四轮。 */
    chassis_ident_poll(&g_chassis, APP_CONTROL_PERIOD_S, raw, online);

    if (chassis_ident_isActive()) {
      /* 上位机接管期间不走遥控链路；交还时 running 已复位，会重新等摇杆回中再使能。 */
      running = false;
    } else {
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
        vx = stick_axis(raw[1], APP_MAX_LINEAR_MPS) * APP_SIGN_VX;
        vy = stick_axis(raw[0], APP_MAX_LINEAR_MPS) * APP_SIGN_VY;
        wz = stick_axis(raw[2], APP_MAX_ANGULAR_RPS) * APP_SIGN_WZ;
      }

      chassis_update(&g_chassis, vx, vy, wz, APP_CONTROL_PERIOD_S);
    }

    chassis_getTelemetry(&g_chassis, &g_chassisTelemetry);

    /* 状态灯：紫=上位机接管，蓝=遥控离线，彩色闪烁=在等某台电调，黄=等摇杆回中，
     *         红=反馈不全，绿=可跑。 */
    if (chassis_ident_isActive()) {
      if (chassis_ident_mode() == CHASSIS_IDENT_MODE_SPOT) {
        /* 单轮点动：沿用"等电调"那套颜色标出正在转的是哪一轮（A红 B绿 C蓝 D白）。 */
        static const uint8_t spotColor[CHASSIS_WHEEL_COUNT][3] = {
            {255U, 0U, 0U},
            {0U, 255U, 0U},
            {0U, 0U, 255U},
            {255U, 255U, 255U}};
        const unsigned w = chassis_ident_spotWheel();
        lamp_write(spotColor[w][0], spotColor[w][1], spotColor[w][2], 0.35f);
      } else {
        const bool outputting = chassis_ident_mode() != CHASSIS_IDENT_MODE_IDLE;
        lamp_write(200U, 0U, 255U, outputting ? 0.35f : 0.12f);
      }
    } else if (!online) {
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

    /* 辨识模式 500 Hz 全速回传，遥控模式 50 Hz。 */
    const unsigned divider = chassis_ident_isActive() ? 1U : APP_TELEMETRY_DIVIDER;
    if (++telemetryTick >= divider) {
      telemetryTick = 0U;
      telemetry_send();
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
