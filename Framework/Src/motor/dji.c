#include "motor/dji.h"

#include "FreeRTOS.h"
#include "runtime.h"
#include "task.h"
#include <math.h>
#include <stddef.h>

#include "debug/log.h"

#define MOTOR_DJI_GROUP_CAPACITY (4U * CAN_COUNT)
#define MOTOR_DJI_REVOLUTION_DEG 360.0f

motor_dji_feedback_t motor_dji_feedback[CAN_COUNT][12];

static motor_dji_feedback_t *feedback(const motor_dji_t *motor) {
  unsigned index = motor->config.deviceId + (motor->config.model == MOTOR_DJI_GM6020 ? 4U : 0U);
  return &motor_dji_feedback[motor->config.bus][index];
}

/* 调度锁内仅有界计算、快照复制及非阻塞 CAN 提交；调用约束见公共头。 */
static uint16_t commandId(const motor_dji_config_t *config) {
  if (config->model == MOTOR_DJI_GM6020)
    return config->deviceId <= 4U ? 0x1feU : 0x2feU;
  else
    return config->deviceId <= 4U ? 0x200U : 0x1ffU;
}

static void invalidate(motor_dji_t *motor) {
  motor->online = false;
  motor->targetCurrent = 0.0f;
  motor->commandTimed = false;
  can_cancelLatest(motor->config.bus, commandId(&motor->config));
}

static void rejectFeedback(motor_dji_t *motor) {
  invalidate(motor);
  /* 异常帧不能作为复位基准，也不能退回异常之前的旧样本。 */
  motor->hasFeedback = false;
}

static bool feedbackUsable(const motor_dji_t *motor) {
  uint32_t loss = can_stats[motor->config.bus].rx_lost;
  uint32_t lossAt_ms = can_stats[motor->config.bus].rx_lost_at_ms;
  uint32_t now_ms = xTaskGetTickCount();
  if (!motor->hasFeedback)
    return false;
  if ((uint32_t)(now_ms - feedback(motor)->receivedAtMs) >= MOTOR_DJI_FEEDBACK_TIMEOUT_MS)
    return false;
  if (loss && (uint32_t)(now_ms - lossAt_ms) < MOTOR_DJI_FEEDBACK_TIMEOUT_MS &&
      (int32_t)(feedback(motor)->receivedAtMs - lossAt_ms) <= 0)
    return false;
  else
    /* 只在本次检查中确认 ISR 没有新增丢帧，不在电机对象中保存计数。 */
    return loss == can_stats[motor->config.bus].rx_lost;
}

static bool updateStatus(motor_dji_t *motor) {
  if (motor->online && !feedbackUsable(motor)) {
    invalidate(motor);
  }
  if (motor->online && motor->commandTimed && (int32_t)(xTaskGetTickCount() - motor->commandExpiresAtMs) >= 0) {
    invalidate(motor);
  }
  return motor->online;
}

static bool track(motor_dji_t *motor, uint16_t encoder, uint32_t receivedAt_ms) {
  if (motor->online) {
    uint32_t elapsed_ms = receivedAt_ms - feedback(motor)->receivedAtMs;
    int delta = (int)encoder - (int)motor->lastEncoder;
    if (delta > 4096) {
      delta -= 8192;
    } else if (delta < -4096) {
      delta += 8192;
    }
    bool invalidFeedback = elapsed_ms >= MOTOR_DJI_FEEDBACK_TIMEOUT_MS;
    if (invalidFeedback) {
      rejectFeedback(motor);
      return false;
    }
    feedback(motor)->totalAngle += delta;
  }
  feedback(motor)->angle = encoder;
  motor->lastEncoder = encoder;
  feedback(motor)->receivedAtMs = receivedAt_ms;
  motor->hasFeedback = true;
  return true;
}

static void updateMeasure(motor_dji_t *motor) {
  const motor_dji_feedback_t *raw = feedback(motor);
  const motor_dji_config_t *config = &motor->config;
  float period_deg = MOTOR_DJI_REVOLUTION_DEG / config->reductionRatio;
  float resolution_deg = period_deg / 8192.0f;
  motor->measure.position = config->direction * ((float)raw->angle * resolution_deg - config->zeroPosition);
  motor->measure.velocity = config->direction * (float)raw->speed * (period_deg / 60.0f);
  motor->measure.totalPosition = config->direction * (float)raw->totalAngle * resolution_deg;
}

/** @cond MOTOR_INTERNAL */
typedef struct {
  can_t bus;
  uint16_t id;
  motor_dji_t *members[4];
} group_t;
/** @endcond */

static group_t groups[MOTOR_DJI_GROUP_CAPACITY];
static size_t groupCount;

static int signed16(const uint8_t *bytes) {
  unsigned value = ((unsigned)bytes[0] << 8) | bytes[1];
  return value >= 32768U ? (int)value - 65536 : (int)value;
}

static bool isRegistered(const motor_dji_t *motor) {
  if (!motor)
    return false;
  for (size_t i = 0; i < groupCount; ++i) {
    for (unsigned j = 0; j < 4U; ++j) {
      if (groups[i].members[j] == motor)
        return true;
    }
  }
  return false;
}

static void require(motor_dji_t *motor) {
  if (!isRegistered(motor))
    debug_panic("DJI object not registered");
}

static void receive(can_t bus, const can_frame_t *frame, uint32_t receivedAt_ms, void *context) {
  (void)bus;
  motor_dji_t *motor = context;
  const motor_dji_config_t *c = &motor->config;
  unsigned encoder = 0U;
  int16_t speed = 0, current = 0;
  bool valid = frame->length == 8U;
  if (valid) {
    encoder = ((unsigned)frame->data[0] << 8) | frame->data[1];
    speed = (int16_t)signed16(&frame->data[2]);
    current = (int16_t)signed16(&frame->data[4]);
    valid = encoder < 8192U;
  }

  vTaskSuspendAll();
  updateStatus(motor);
  if (!valid) {
    rejectFeedback(motor);
    (void)xTaskResumeAll();
    return;
  }
  if (!track(motor, (uint16_t)encoder, receivedAt_ms)) {
    (void)xTaskResumeAll();
    return;
  }
  feedback(motor)->speed = speed;
  feedback(motor)->current = current;
  if (c->model != MOTOR_DJI_M2006) {
    feedback(motor)->temperature = frame->data[6];
  }
  updateMeasure(motor);
  if (motor->initialResetPending && feedbackUsable(motor)) {
    (void)motor_dji_reset(motor);
  }
  updateStatus(motor);
  (void)xTaskResumeAll();
}

static float commandScale(const motor_dji_t *motor) {
  if (motor->config.model == MOTOR_DJI_M2006)
    return 1000.0f;
  if (motor->config.model == MOTOR_DJI_M3508)
    return 16384.0f / 20.0f;
  else
    return 16384.0f / 3.0f;
}

static float currentLimit(const motor_dji_t *motor) {
  if (motor->config.model == MOTOR_DJI_M2006)
    return 10.0f;
  if (motor->config.model == MOTOR_DJI_M3508)
    return 20.0f;
  else
    return 3.0f;
}

static void process(void *context) {
  group_t *group = context;
  uint32_t now_ms = xTaskGetTickCount();
  can_frame_t frame = {.id = group->id, .length = 8U};
  uint32_t expiresAt_ms = now_ms + 20U;
  for (unsigned i = 0; i < 4U; ++i) {
    motor_dji_t *motor = group->members[i];
    if (!motor)
      continue;
    if (!updateStatus(motor))
      continue;
    int value = (int)lroundf(motor->targetCurrent * motor->config.direction * commandScale(motor));
    uint16_t raw = (uint16_t)value;
    frame.data[2U * i] = (uint8_t)(raw >> 8);
    frame.data[2U * i + 1U] = (uint8_t)raw;
    uint32_t feedbackDeadline_ms = feedback(motor)->receivedAtMs + MOTOR_DJI_FEEDBACK_TIMEOUT_MS;
    if ((int32_t)(feedbackDeadline_ms - expiresAt_ms) < 0) {
      expiresAt_ms = feedbackDeadline_ms;
    }
    if (motor->commandTimed && (int32_t)(motor->commandExpiresAtMs - expiresAt_ms) < 0) {
      expiresAt_ms = motor->commandExpiresAtMs;
    }
  }
  (void)can_sendLatest(group->bus, &frame, expiresAt_ms);
}

static void createImpl(motor_dji_t *motor, const motor_dji_config_t *config) {
  motorRuntime_requireRegistration();
  if (!motor)
    debug_panic("DJI create invalid");
  if (!config)
    debug_panic("DJI create invalid");
  if (isRegistered(motor))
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
  uint16_t id = commandId(config);
  bool gimbal = config->model == MOTOR_DJI_GM6020;
  group_t *group = NULL;
  for (size_t i = 0; i < groupCount; ++i) {
    if (groups[i].bus == config->bus && groups[i].id == id) {
      group = &groups[i];
      break;
    }
  }
  bool newGroup = group == NULL;
  if (!group) {
    if (groupCount == MOTOR_DJI_GROUP_CAPACITY)
      debug_panic("DJI group budget");
    group = &groups[groupCount++];
    group->bus = config->bus;
    group->id = id;
  }
  unsigned slot = (config->deviceId - 1U) % 4U;
  if (group->members[slot])
    debug_panic("DJI group conflict");
  motor->config = *config;
  motor->hasFeedback = false;
  motor->initialResetPending = true;
  group->members[slot] = motor;
  uint16_t feedbackId = (uint16_t)((gimbal ? 0x204U : 0x200U) + config->deviceId);
  can_claimEndpoint(config->bus, feedbackId, id, 0x7ffU, group);
  if (newGroup) {
    can_reserveLatest(config->bus, id);
    motorRuntime_register(process, group);
  }
  can_subscribe(config->bus, feedbackId, 0x7ffU, receive, motor);
}

void motor_dji_create(motor_dji_t *motor, const motor_dji_config_t *config) {
  vTaskSuspendAll();
  createImpl(motor, config);
  (void)xTaskResumeAll();
}

bool motor_dji_getMeasure(motor_dji_t *motor, motor_dji_measure_t *out) {
  vTaskSuspendAll();
  require(motor);
  if (!out)
    debug_panic("DJI read null");
  bool result = updateStatus(motor);
  if (result) {
    *out = motor->measure;
  }
  (void)xTaskResumeAll();
  return result;
}

void motor_dji_setCurrent(motor_dji_t *motor, float current_A) {
  vTaskSuspendAll();
  require(motor);
  bool online = updateStatus(motor);
  if (online && fabsf(current_A) <= currentLimit(motor)) {
    can_cancelLatest(motor->config.bus, commandId(&motor->config));
    motor->targetCurrent = current_A;
    motor->commandTimed = true;
    motor->commandExpiresAtMs = xTaskGetTickCount() + MOTOR_DJI_COMMAND_TIMEOUT_MS;
  }
  (void)xTaskResumeAll();
}

void motor_dji_stop(motor_dji_t *motor) {
  vTaskSuspendAll();
  require(motor);
  motor->targetCurrent = 0.0f;
  motor->commandTimed = false;
  can_cancelLatest(motor->config.bus, commandId(&motor->config));
  (void)xTaskResumeAll();
}

bool motor_dji_reset(motor_dji_t *motor) {
  vTaskSuspendAll();
  require(motor);
  invalidate(motor);
  bool result = feedbackUsable(motor);
  if (result) {
    feedback(motor)->totalAngle = 0;
    updateMeasure(motor);
    motor->online = true;
    motor->initialResetPending = false;
  }
  (void)xTaskResumeAll();
  return result;
}
