#include "motor/dji.h"

#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stddef.h>

#include "debug/panic.h"
#include "core/watchdog.h"
#include "algorithm/encode.h"

#define MOTOR_DJI_DEG_TO_RAD 0.01745329251994329577f

motor_dji_feedback_t motor_dji_feedback[CAN_COUNT][12];
static watchdog_t *feedbackWatchdogs[CAN_COUNT][12];

/** 同一总线和命令 ID 的四槽发送组。 */
static struct group {
  can_t bus;
  uint16_t id;
  motor_dji_t *members[4];
} groups[4U * CAN_COUNT];
static size_t groupCount;

static void receive(can_t bus, const can_frame_t *frame, uint32_t receivedAt_ms, void *context) {
  (void)context;
  if (frame->id < 0x201U || frame->id > 0x20bU)
    return;
  unsigned index = frame->id - 0x200U;
  motor_dji_feedback_t *raw = &motor_dji_feedback[bus][index];
  watchdog_t *watchdog = feedbackWatchdogs[bus][index];

  /* 锁外解码，型号未知时温度字节也按协议原值保存。 */
  unsigned encoder = 0U;
  int16_t speed = 0, current = 0;
  int valid = frame->length == 8U;
  if (valid) {
    encoder = encode_readU16Be(frame->data);
    speed = encode_readI16Be(frame->data + 2);
    current = encode_readI16Be(frame->data + 4);
    valid = encoder < 8192U;
  }

  vTaskSuspendAll();
  if (!valid) {
    raw->receivedAtMs = receivedAt_ms - MOTOR_DJI_FEEDBACK_TIMEOUT_MS;
    watchdog_expire(watchdog);
    (void)xTaskResumeAll();
    return;
  }

  /* 前帧仍新鲜时累计最短角差，否则仅重建差分基准。 */
  if ((uint32_t)(receivedAt_ms - raw->receivedAtMs) < MOTOR_DJI_FEEDBACK_TIMEOUT_MS) {
    int32_t delta = (int32_t)encoder - (int32_t)raw->angle;
    if (delta > 4096) {
      delta -= 8192;
    } else if (delta < -4096) {
      delta += 8192;
    }
    raw->totalAngle += delta;
  }
  raw->angle = (uint16_t)encoder;
  raw->receivedAtMs = receivedAt_ms;
  raw->speed = speed;
  raw->current = current;
  raw->temperature = frame->data[6];
  watchdog_feed(watchdog, receivedAt_ms);
  (void)xTaskResumeAll();
}

static void djiTask(void *argument) {
  (void)argument;
  for (;;) {
    /* 检查阶段：逐组更新反馈在线状态。 */
    for (size_t i = 0; i < groupCount; ++i) {
      struct group *group = &groups[i];

      vTaskSuspendAll();
      uint32_t checkedAt_ms = xTaskGetTickCount();
      /* 只按反馈时效标记离线，不修改命令或操作待发帧。 */
      for (unsigned slot = 0; slot < 4U; ++slot) {
        motor_dji_t *motor = group->members[slot];
        if (!motor || !motor->online)
          continue;
        if (!motor->feedbackOnline->status ||
            (uint32_t)(checkedAt_ms - motor->feedback->receivedAtMs) >= MOTOR_DJI_FEEDBACK_TIMEOUT_MS) {
          motor->online = 0;
          continue;
        }
      }
      (void)xTaskResumeAll();
    }

    /* 发送阶段：按当前时间判断命令期限，离线或到期的槽填零，保留命令值。 */
    for (size_t i = 0; i < groupCount; ++i) {
      struct group *group = &groups[i];
      can_frame_t frame = {.id = group->id, .length = 8U};
      vTaskSuspendAll();
      uint32_t sentAt_ms = xTaskGetTickCount();
      for (unsigned slot = 0; slot < 4U; ++slot) {
        motor_dji_t *motor = group->members[slot];
        if (!motor || !motor->online)
          continue;
        if ((int32_t)(sentAt_ms - motor->commandExpiresAtMs) >= 0)
          continue;
        encode_writeI16Be(frame.data + 2U * slot, motor->commandCurrent);
      }
      (void)can_sendLatest(group->bus, &frame, sentAt_ms + 20U);
      (void)xTaskResumeAll();
    }
    vTaskDelay(pdMS_TO_TICKS(1U));
  }
}

void motor_dji_init(void) {
  uint32_t expiredAt_ms = xTaskGetTickCount() - MOTOR_DJI_FEEDBACK_TIMEOUT_MS;
  for (unsigned bus = 0; bus < CAN_COUNT; ++bus) {
    for (unsigned index = 1; index < 12U; ++index) {
      motor_dji_feedback[bus][index].receivedAtMs = expiredAt_ms;
      feedbackWatchdogs[bus][index] = watchdog_register(MOTOR_DJI_FEEDBACK_TIMEOUT_MS);
    }
  }
  if (xTaskCreate(djiTask, "djiMotor", 512U, NULL, 32, NULL) != pdPASS)
    debug_panic("DJI task creation failed");
  for (unsigned bus = 0; bus < CAN_COUNT; ++bus) {
    can_subscribe((can_t)bus, 0x200U, 0x7f0U, receive, NULL);
  }
}

void motor_dji_create(motor_dji_t *motor, const motor_dji_config_t *config) {
  /* 配置检查与固定参数计算均在发布对象前、调度锁外完成。 */
  if (!motor)
    debug_panic("DJI create invalid");
  if (!config)
    debug_panic("DJI create invalid");
  if ((unsigned)config->bus >= CAN_COUNT)
    debug_panic("Motor bus invalid");
  if ((config->direction != 1 && config->direction != -1))
    debug_panic("DJI config invalid");
  if ((unsigned)config->model > MOTOR_DJI_GM6020)
    debug_panic("DJI config invalid");
  if (!config->deviceId)
    debug_panic("DJI config invalid");
  if (config->deviceId > (config->model == MOTOR_DJI_GM6020 ? 7U : 8U))
    debug_panic("DJI config invalid");
  if (config->reductionRatio <= 0.0f)
    debug_panic("DJI config invalid");
  if (config->reductionRatio != 1.0f && config->zeroPosition != 0.0f)
    debug_panic("DJI zero position requires output encoder");

  /* 按型号映射反馈地址、命令组及组内槽位。 */
  uint16_t id;
  unsigned slot = (config->deviceId - 1U) % 4U;
  unsigned feedbackIndex;
  if (config->model == MOTOR_DJI_GM6020) {
    if (config->deviceId <= 4U) {
      id = 0x1feU;
    } else {
      id = 0x2feU;
    }
    feedbackIndex = config->deviceId + 4U;
  } else {
    if (config->deviceId <= 4U) {
      id = 0x200U;
    } else {
      id = 0x1ffU;
    }
    feedbackIndex = config->deviceId;
  }

  /* 预计算型号电流量程，运行时不再按型号换算命令。 */
  float commandScale;
  float currentLimit;
  if (config->model == MOTOR_DJI_M2006) {
    commandScale = 1000.0f;
    currentLimit = 10.0f;
  } else if (config->model == MOTOR_DJI_M3508) {
    commandScale = 16384.0f / 20.0f;
    currentLimit = 20.0f;
  } else {
    commandScale = 16384.0f / 3.0f;
    currentLimit = 3.0f;
  }

  float period_deg = config->direction * 360.0f / config->reductionRatio;

  /* 登记由调用方串行，锁外查找已有组或空闲组并检查槽位。 */
  size_t groupIndex = 0;
  while (groupIndex < groupCount && (groups[groupIndex].bus != config->bus || groups[groupIndex].id != id)) {
    ++groupIndex;
  }
  if (groupIndex == sizeof(groups) / sizeof(groups[0]))
    debug_panic("DJI group budget");
  struct group *group = &groups[groupIndex];
  if (group->members[slot])
    debug_panic("DJI group conflict");

  /* 先初始化未发布对象，绑定初始化时已开始接收的反馈槽。 */
  *motor = (motor_dji_t){
      .feedback = &motor_dji_feedback[config->bus][feedbackIndex],
      .feedbackOnline = feedbackWatchdogs[config->bus][feedbackIndex],
      .positionOffset_deg = config->direction * config->zeroPosition,
      .positionScale = period_deg * (1.0f / 8192.0f),
      .velocityScale = period_deg * (1.0f / 60.0f),
      .commandScale = config->direction * commandScale,
      .currentLimit = currentLimit,
      .commandId = id,
      .bus = config->bus,
      .model = config->model,
  };

  /* 锁内绑定 CAN 资源，完成后才把对象发布给发送线程。 */
  vTaskSuspendAll();
  if (groupIndex == groupCount) {
    group->bus = config->bus;
    group->id = id;
    can_reserveLatest(config->bus, id);
    ++groupCount;
  }
  group->members[slot] = motor;
  (void)xTaskResumeAll();

  /* 锁外等待合法反馈建立累计零点，不阻塞 CAN 接收与发送线程。 */
  while (!motor_dji_reset(motor)) {
    vTaskDelay(pdMS_TO_TICKS(1U));
  }
}

int motor_dji_getMeasure(motor_dji_t *motor, motor_dji_measure_t *out) {
  if (!out)
    debug_panic("DJI read null");

  vTaskSuspendAll();
  if (!motor->online) {
    (void)xTaskResumeAll();
    return 0;
  }
  int16_t speed = motor->feedback->speed;
  int64_t totalAngle = motor->feedback->totalAngle;
  (void)xTaskResumeAll();

  *out = (motor_dji_measure_t){
      .position = (float)totalAngle * motor->positionScale - motor->positionOffset_deg,
      .velocity = (float)speed * motor->velocityScale,
  };
  return 1;
}

int motor_dji_getPosition_deg(const motor_dji_t *motor, float *out) {
  if (!out)
    debug_panic("DJI read null");

  vTaskSuspendAll();
  if (!motor->online) {
    (void)xTaskResumeAll();
    return 0;
  }

  *out = (float)motor->feedback->totalAngle * motor->positionScale - motor->positionOffset_deg;
  (void)xTaskResumeAll();

  return 1;
}

int motor_dji_getPosition_rad(const motor_dji_t *motor, float *out) {
  if (!motor_dji_getPosition_deg(motor, out))
    return 0;
  *out *= MOTOR_DJI_DEG_TO_RAD;
  return 1;
}

int motor_dji_getAngle(const motor_dji_t *motor, uint16_t *out) {
  if (!out)
    debug_panic("DJI read null");

  vTaskSuspendAll();
  int online = motor->online;
  if (online) {
    *out = motor->feedback->angle;
  }
  (void)xTaskResumeAll();
  return online;
}

int motor_dji_getVelocity_deg_s(const motor_dji_t *motor, float *out) {
  if (!out)
    debug_panic("DJI read null");

  vTaskSuspendAll();
  if (!motor->online) {
    (void)xTaskResumeAll();
    return 0;
  }
  *out = (float)motor->feedback->speed * motor->velocityScale;
  (void)xTaskResumeAll();

  return 1;
}

int motor_dji_getVelocity_rad_s(const motor_dji_t *motor, float *out) {
  if (!motor_dji_getVelocity_deg_s(motor, out))
    return 0;
  *out *= MOTOR_DJI_DEG_TO_RAD;
  return 1;
}

int motor_dji_getVelocity_rpm(const motor_dji_t *motor, float *out) {
  if (!motor_dji_getVelocity_deg_s(motor, out))
    return 0;
  *out /= 6.0f;
  return 1;
}

int motor_dji_getSpeed(const motor_dji_t *motor, int16_t *out) {
  if (!out)
    debug_panic("DJI read null");

  vTaskSuspendAll();
  int online = motor->online;
  if (online) {
    *out = motor->feedback->speed;
  }
  (void)xTaskResumeAll();
  return online;
}

int motor_dji_getTotalAngle(const motor_dji_t *motor, int64_t *out) {
  if (!out)
    debug_panic("DJI read null");

  vTaskSuspendAll();
  int online = motor->online;
  if (online) {
    *out = motor->feedback->totalAngle;
  }
  (void)xTaskResumeAll();
  return online;
}

void motor_dji_setCurrent(motor_dji_t *motor, float current_A) {
  if (fabsf(current_A) > motor->currentLimit)
    debug_panic("DJI current limit exceeded");
  int16_t commandCurrent = (int16_t)lroundf(current_A * motor->commandScale);
  vTaskSuspendAll();
  if (motor->online) {
    can_cancelLatest(motor->bus, motor->commandId);
    motor->commandCurrent = commandCurrent;
    motor->commandExpiresAtMs = xTaskGetTickCount() + MOTOR_DJI_COMMAND_TIMEOUT_MS;
  }
  (void)xTaskResumeAll();
}

void motor_dji_stop(motor_dji_t *motor) {
  vTaskSuspendAll();
  motor->commandCurrent = 0;
  can_cancelLatest(motor->bus, motor->commandId);
  (void)xTaskResumeAll();
}

int motor_dji_reset(motor_dji_t *motor) {
  vTaskSuspendAll();
  motor->commandCurrent = 0;
  can_cancelLatest(motor->bus, motor->commandId);
  motor->online = motor->feedbackOnline->status &&
                  (uint32_t)(xTaskGetTickCount() - motor->feedback->receivedAtMs) < MOTOR_DJI_FEEDBACK_TIMEOUT_MS;
  if (motor->online) {
    motor->feedback->totalAngle = 0;
  }
  (void)xTaskResumeAll();
  return motor->online;
}
