#include "motor/dm.h"

#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

#include "algorithm/encode.h"
#include "debug/panic.h"

#define MOTOR_DM_RAD_TO_DEG 57.295779513082320877f
#define MOTOR_DM_DEG_TO_RAD 0.01745329251994329577f
#define MOTOR_DM_KP_MAX (500.0f * MOTOR_DM_DEG_TO_RAD)
#define MOTOR_DM_KD_MAX (5.0f * MOTOR_DM_DEG_TO_RAD)
#define MOTOR_DM_CAPACITY (8U * CAN_COUNT)
#define REQUEST_INTERVAL_MS 20U
#define PROTOCOL_TIMEOUT_MS 500U

/* V1.1 参数回复使用配置的 Master ID，32 位值小端。
 * CTRL_MODE 的 1/2/3 对应 MIT/位置速度/速度；0x7FF 保留及核对规则见 dm.h。 */
static const uint8_t protocolRegisters[] = {0x0aU, 0x15U, 0x16U, 0x17U};

/** @cond DM_INTERNAL */
enum { REQUEST_ENABLE, REQUEST_DISABLE, REQUEST_CLEAR };
typedef struct {
  motor_dm_phase_t pending;
  motor_dm_phase_t waiting;
  uint8_t code;
} request_t;
/** @endcond */

static const request_t requests[] = {
    [REQUEST_ENABLE] = {MOTOR_DM_ENABLE_PENDING, MOTOR_DM_ENABLE_WAIT, 0xfcU},
    [REQUEST_DISABLE] = {MOTOR_DM_DISABLE_PENDING, MOTOR_DM_DISABLE_WAIT, 0xfdU},
    [REQUEST_CLEAR] = {MOTOR_DM_CLEAR_PENDING, MOTOR_DM_CLEAR_WAIT, 0xfbU},
};

static motor_dm_t *motors[MOTOR_DM_CAPACITY];
static size_t motorCount;
static int started;

/* 调度锁内仅有界计算、快照复制及非阻塞 CAN 提交；调用约束见公共头。 */
static uint16_t commandId(const motor_dm_t *motor) {
  return (uint16_t)(motor->config.deviceId + 0x100U * (unsigned)motor->config.mode);
}

static int feedbackUsable(const motor_dm_t *motor) {
  uint32_t loss = can_stats[motor->config.bus].rx_lost;
  uint32_t lossAt_ms = can_stats[motor->config.bus].rx_lost_at_ms;
  uint32_t now_ms = xTaskGetTickCount();
  if (motor->protocolState != MOTOR_DM_PROTOCOL_VERIFIED)
    return 0;
  if (!motor->feedbackWatchdog->status)
    return 0;
  if ((uint32_t)(now_ms - motor->measure.receivedAtMs) >= MOTOR_DM_FEEDBACK_TIMEOUT_MS)
    return 0;
  if (loss && (uint32_t)(now_ms - lossAt_ms) < MOTOR_DM_FEEDBACK_TIMEOUT_MS &&
      (int32_t)(motor->measure.receivedAtMs - lossAt_ms) <= 0)
    return 0;
  else
    return loss == can_stats[motor->config.bus].rx_lost;
}

static const request_t *requestForPhase(motor_dm_phase_t phase) {
  for (unsigned i = 0; i < sizeof(requests) / sizeof(requests[0]); ++i) {
    if (phase == requests[i].pending || phase == requests[i].waiting)
      return &requests[i];
  }
  return NULL;
}

static int enabling(motor_dm_phase_t phase) { return requestForPhase(phase) == &requests[REQUEST_ENABLE]; }
static int clearing(motor_dm_phase_t phase) { return requestForPhase(phase) == &requests[REQUEST_CLEAR]; }

static void beginRequest(motor_dm_t *motor, motor_dm_phase_t request, uint32_t now_ms) {
  motor->command = (motor_dm_command_t){0};
  if (request != MOTOR_DM_ENABLE_PENDING) {
    motor->enableResetPending = 0;
  }
  if (requestForPhase(request) == requestForPhase(motor->phase))
    return;
  can_cancelLatest(motor->config.bus, commandId(motor));
  motor->phase = request;
  motor->requestedAtMs = now_ms;
}

static void invalidate(motor_dm_t *motor) {
  motor->online = 0;
  beginRequest(motor, MOTOR_DM_DISABLE_PENDING, xTaskGetTickCount());
}

static void restartVerification(motor_dm_t *motor) {
  motor->protocolState = MOTOR_DM_PROTOCOL_UNCHECKED;
  motor->protocolIndex = 0;
  motor->protocolWaiting = 0;
  watchdog_expire(motor->feedbackWatchdog);
  motor->online = 0;
}

static void verifyProtocol(motor_dm_t *motor) {
  uint32_t now_ms = xTaskGetTickCount();
  /* 每次使能前核对设备参数，等待匹配回复或超时。 */
  if (motor->protocolState == MOTOR_DM_PROTOCOL_UNCHECKED) {
    motor->protocolState = MOTOR_DM_PROTOCOL_CHECKING;
    motor->protocolStartedAtMs = now_ms;
  }
  if (motor->protocolState != MOTOR_DM_PROTOCOL_CHECKING)
    return;
  if ((uint32_t)(now_ms - motor->protocolStartedAtMs) >= PROTOCOL_TIMEOUT_MS) {
    motor->protocolState = MOTOR_DM_PROTOCOL_TIMEOUT;
    if (enabling(motor->phase)) {
      invalidate(motor);
    }
    return;
  }
  if (motor->protocolWaiting && (uint32_t)(now_ms - motor->protocolLastEnqueuedAtMs) < REQUEST_INTERVAL_MS)
    return;
  can_frame_t frame = {.id = 0x7ffU, .length = 4U};
  encode_writeU16Le(frame.data, motor->config.deviceId);
  frame.data[2] = 0x33U;
  frame.data[3] = protocolRegisters[motor->protocolIndex];
  if (can_send(motor->config.bus, &frame) == 0) {
    if (!motor->protocolWaiting) {
      motor->protocolFirstEnqueuedAtMs = now_ms;
    }
    motor->protocolLastEnqueuedAtMs = now_ms;
    motor->protocolWaiting = 1;
  }
}

static int protocolValueMatches(const motor_dm_t *motor, unsigned index, const uint8_t *data) {
  if (index == 0U)
    return encode_readU32Le(data) == (uint32_t)motor->config.mode + 1U;
  float value = encode_readF32Le(data);
  if (index == 1U || index == 2U) {
    value *= MOTOR_DM_RAD_TO_DEG;
  }
  float expected;
  if (index == 1U) {
    expected = motor->config.protocolPositionMax;
  } else if (index == 2U) {
    expected = motor->config.protocolVelocityMax;
  } else {
    expected = motor->config.protocolTorqueMax;
  }
  return value == expected;
}

static int receiveProtocol(motor_dm_t *motor, const can_frame_t *frame, uint32_t receivedAt_ms) {
  if (frame->length != 8U)
    return 0;
  if (frame->data[0] != motor->config.deviceId)
    return 0;
  if (frame->data[1] != 0U)
    return 0;
  if (frame->data[2] != 0x33U)
    return 0;
  unsigned index = 0;
  while (index < sizeof(protocolRegisters) && frame->data[3] != protocolRegisters[index]) {
    ++index;
  }
  if (index == sizeof(protocolRegisters))
    return 0;
  /* 参数回复与停用反馈共用 ID，没有独立帧类型。核对阶段只确认当前请求；
   * 核对完成后只忽略寄存器和值都匹配的重复回复，不能仅凭编码器字节 00 33 丢弃反馈。 */
  int matches = protocolValueMatches(motor, index, frame->data + 4);
  if (motor->protocolState == MOTOR_DM_PROTOCOL_VERIFIED)
    return matches;
  if (motor->protocolState != MOTOR_DM_PROTOCOL_CHECKING)
    return 1;
  if (!motor->protocolWaiting)
    return 1;
  if (index != motor->protocolIndex)
    return 1;
  if ((int32_t)(receivedAt_ms - motor->protocolFirstEnqueuedAtMs) <= 0)
    return 1;
  if ((uint32_t)(xTaskGetTickCount() - motor->protocolStartedAtMs) >= PROTOCOL_TIMEOUT_MS)
    return 1;
  if (!matches) {
    motor->protocolState = MOTOR_DM_PROTOCOL_MISMATCH;
    invalidate(motor);
  } else {
    motor->protocolWaiting = 0;
    if (++motor->protocolIndex == sizeof(protocolRegisters)) {
      motor->protocolState = MOTOR_DM_PROTOCOL_VERIFIED;
      watchdog_expire(motor->feedbackWatchdog);
    }
  }
  return 1;
}

static void track(motor_dm_t *motor, uint16_t positionRaw, float position_deg, uint32_t receivedAt_ms) {
  if (motor->online) {
    /* 按原始编码差累计，不展开 PMAX 边界。 */
    uint32_t elapsed_ms = receivedAt_ms - motor->measure.receivedAtMs;
    double resolution_deg = 2.0 * (double)motor->config.protocolPositionMax / 65535.0;
    double delta_deg = (double)((int32_t)positionRaw - (int32_t)motor->lastPositionRaw) * resolution_deg;
    if (elapsed_ms >= MOTOR_DM_FEEDBACK_TIMEOUT_MS) {
      invalidate(motor);
    } else {
      motor->measure.accumulatedPosition += delta_deg * motor->config.direction;
    }
  }
  motor->lastPositionRaw = positionRaw;
  motor->measure.position = position_deg;
  motor->measure.receivedAtMs = receivedAt_ms;
  watchdog_feed(motor->feedbackWatchdog, receivedAt_ms);
}

static void require(motor_dm_t *motor) {
  if (!motor || motor->phase == MOTOR_DM_UNREGISTERED)
    debug_panic("DM object not registered");
}

static float decode(unsigned value, float maximum, unsigned bits) {
  return ((float)value / (float)((1U << bits) - 1U) * 2.0f - 1.0f) * maximum;
}

static unsigned encode(float value, float minimum, float maximum, unsigned bits) {
  float normalized = (value - minimum) / (maximum - minimum);
  /* 只吸收端点浮点舍入；所有调用在此前完成范围验证。 */
  if (normalized < 0.0f) {
    normalized = 0.0f;
  }
  if (normalized > 1.0f) {
    normalized = 1.0f;
  }
  return (unsigned)(normalized * (float)((1U << bits) - 1U));
}

static void refresh(motor_dm_t *motor) {
  uint32_t now_ms = xTaskGetTickCount();
  if ((enabling(motor->phase) || clearing(motor->phase)) &&
      (uint32_t)(now_ms - motor->requestedAtMs) >= MOTOR_DM_REQUEST_TIMEOUT_MS) {
    beginRequest(motor, MOTOR_DM_DISABLE_PENDING, now_ms);
  }
  int fresh = feedbackUsable(motor);
  int active = motor->phase == MOTOR_DM_READY || motor->phase == MOTOR_DM_ACTIVE;
  if (!fresh && (motor->online || active)) {
    invalidate(motor);
    restartVerification(motor);
    return;
  }
  if (fresh && ((active && motor->measure.deviceStatus != 1U) ||
                (motor->measure.deviceStatus > 1U && (motor->online || enabling(motor->phase))))) {
    invalidate(motor);
    return;
  }
  if (fresh && motor->measure.deviceStatus == 1U && motor->phase == MOTOR_DM_IDLE) {
    beginRequest(motor, MOTOR_DM_DISABLE_PENDING, now_ms);
  }
}

static void receive(can_t bus, const can_frame_t *frame, uint32_t receivedAt_ms, void *context) {
  (void)bus;
  motor_dm_t *motor = context;
  const motor_dm_config_t *c = &motor->config;
  int valid = frame->length == 8U && (frame->data[0] & 0x0fU) == c->deviceId;
  unsigned p = 0U;
  float position_deg = 0.0f, velocity_deg_s = 0.0f, torque_N_m = 0.0f;
  if (valid) {
    p = encode_readU16Be(frame->data + 1);
    unsigned v = ((unsigned)frame->data[3] << 4) | (frame->data[4] >> 4);
    unsigned t = ((unsigned)(frame->data[4] & 0x0fU) << 8) | frame->data[5];
    position_deg = c->direction * (decode(p, c->protocolPositionMax, 16U) - c->zeroPosition);
    velocity_deg_s = c->direction * decode(v, c->protocolVelocityMax, 12U);
    torque_N_m = c->direction * decode(t, c->protocolTorqueMax, 12U);
  }

  vTaskSuspendAll();
  refresh(motor);
  if (receiveProtocol(motor, frame, receivedAt_ms)) {
    (void)xTaskResumeAll();
    return;
  }
  if (!valid) {
    watchdog_expire(motor->feedbackWatchdog);
    invalidate(motor);
    (void)xTaskResumeAll();
    return;
  }
  unsigned state = frame->data[0] >> 4;
  /* 未核对时只消费管理状态，禁止按尚未确认的量程发布测量。 */
  if (motor->protocolState != MOTOR_DM_PROTOCOL_VERIFIED) {
    motor->measure.deviceStatus = (uint8_t)state;
    if ((int32_t)(receivedAt_ms - motor->firstEnqueuedAtMs) > 0 && state == 0U &&
        (motor->phase == MOTOR_DM_DISABLE_WAIT || motor->phase == MOTOR_DM_CLEAR_WAIT)) {
      motor->phase = MOTOR_DM_IDLE;
    }
    (void)xTaskResumeAll();
    return;
  }
  track(motor, (uint16_t)p, position_deg, receivedAt_ms);
  motor->measure.velocity = velocity_deg_s;
  motor->measure.torque = torque_N_m;
  motor->measure.driverTemperature = frame->data[6];
  motor->measure.motorTemperature = frame->data[7];
  motor->measure.deviceStatus = (uint8_t)state;
  /* 只有已入队请求才接受确认，且反馈必须晚于首次入队。 */
  int afterRequest = (int32_t)(receivedAt_ms - motor->firstEnqueuedAtMs) > 0;
  if (afterRequest && motor->phase == MOTOR_DM_ENABLE_WAIT && state == 1U) {
    motor->phase = MOTOR_DM_READY;
  } else if (afterRequest && state == 0U &&
             (motor->phase == MOTOR_DM_DISABLE_WAIT || motor->phase == MOTOR_DM_CLEAR_WAIT)) {
    motor->phase = MOTOR_DM_IDLE;
  }
  refresh(motor);
  if ((motor->initialResetPending || motor->enableResetPending) &&
      (motor->phase == MOTOR_DM_IDLE || motor->phase == MOTOR_DM_READY) && feedbackUsable(motor) && state <= 1U) {
    (void)motor_dm_reset(motor);
  }
  (void)xTaskResumeAll();
}

static void makeCommand(const motor_dm_t *motor, can_frame_t *frame) {
  const motor_dm_config_t *c = &motor->config;
  float sign = c->direction;
  frame->id = commandId(motor);
  frame->length = 8U;
  /* MIT 按角度制量程归一化；浮点模式在提交协议帧前换回弧度制。 */
  if (c->mode == MOTOR_DM_MODE_MIT) {
    const motor_dm_command_t *cmd = &motor->command;
    unsigned p = encode(sign * cmd->position + c->zeroPosition, -c->protocolPositionMax, c->protocolPositionMax, 16U);
    unsigned v = encode(sign * cmd->velocity, -c->protocolVelocityMax, c->protocolVelocityMax, 12U);
    unsigned t = encode(sign * cmd->torqueFeedforward, -c->protocolTorqueMax, c->protocolTorqueMax, 12U);
    unsigned kp = encode(cmd->kp, 0.0f, MOTOR_DM_KP_MAX, 12U);
    unsigned kd = encode(cmd->kd, 0.0f, MOTOR_DM_KD_MAX, 12U);
    encode_writeU16Be(frame->data, (uint16_t)p);
    frame->data[2] = (uint8_t)(v >> 4);
    frame->data[3] = (uint8_t)((v << 4) | (kp >> 8));
    frame->data[4] = (uint8_t)kp;
    frame->data[5] = (uint8_t)(kd >> 4);
    frame->data[6] = (uint8_t)((kd << 4) | (t >> 8));
    frame->data[7] = (uint8_t)t;
  } else if (c->mode == MOTOR_DM_MODE_POSITION_VELOCITY) {
    encode_writeF32Le(frame->data, (sign * motor->command.position + c->zeroPosition) * MOTOR_DM_DEG_TO_RAD);
    encode_writeF32Le(frame->data + 4, motor->command.velocityLimit * MOTOR_DM_DEG_TO_RAD);
  } else {
    frame->length = 4U;
    encode_writeF32Le(frame->data, sign * motor->command.velocity * MOTOR_DM_DEG_TO_RAD);
  }
}

static void process(motor_dm_t *motor) {
  refresh(motor);
  verifyProtocol(motor);
  uint32_t now_ms = xTaskGetTickCount();
  motor_dm_phase_t phase = motor->phase;
  const request_t *request = requestForPhase(phase);
  if (request == &requests[REQUEST_ENABLE] && motor->protocolState != MOTOR_DM_PROTOCOL_VERIFIED)
    return;
  if (request) {
    int waiting = phase == request->waiting;
    if (waiting && (uint32_t)(now_ms - motor->lastEnqueuedAtMs) < REQUEST_INTERVAL_MS)
      return;
    can_frame_t frame = {.id = commandId(motor), .length = 8U};
    memset(frame.data, 0xff, sizeof(frame.data));
    frame.data[7] = request->code;
    uint32_t life_ms = REQUEST_INTERVAL_MS;
    if (request != &requests[REQUEST_DISABLE]) {
      uint32_t left_ms = MOTOR_DM_REQUEST_TIMEOUT_MS - (now_ms - motor->requestedAtMs);
      if (left_ms < life_ms) {
        life_ms = left_ms;
      }
    }
    if (can_sendLatest(motor->config.bus, &frame, now_ms + life_ms) == 0) {
      if (!waiting) {
        motor->firstEnqueuedAtMs = now_ms;
      }
      motor->lastEnqueuedAtMs = now_ms;
      motor->phase = request->waiting;
    }
    return;
  }
  if (phase != MOTOR_DM_ACTIVE)
    return;
  can_frame_t frame = {0};
  makeCommand(motor, &frame);
  uint32_t expiresAt_ms = now_ms + REQUEST_INTERVAL_MS;
  uint32_t feedbackDeadline_ms = motor->measure.receivedAtMs + MOTOR_DM_FEEDBACK_TIMEOUT_MS;
  if ((int32_t)(feedbackDeadline_ms - expiresAt_ms) < 0) {
    expiresAt_ms = feedbackDeadline_ms;
  }
  (void)can_sendLatest(motor->config.bus, &frame, expiresAt_ms);
}

static void dmTask(void *argument) {
  (void)argument;
  uint32_t next_ms = xTaskGetTickCount();
  for (;;) {
    for (size_t i = 0;; ++i) {
      vTaskSuspendAll();
      if (i == motorCount) {
        (void)xTaskResumeAll();
        break;
      }
      process(motors[i]);
      (void)xTaskResumeAll();
    }
    next_ms++;
    uint32_t now_ms = xTaskGetTickCount();
    if ((int32_t)(now_ms - next_ms) >= 0) {
      next_ms = now_ms + 1U;
    }
    TickType_t waitFrom_ms = xTaskGetTickCount();
    if ((int32_t)(next_ms - waitFrom_ms) > 0) {
      vTaskDelayUntil(&waitFrom_ms, next_ms - waitFrom_ms);
    }
  }
}

void motor_dm_init(void) {
  if (started)
    debug_panic("DM already initialized");
  started = 1;
  if (xTaskCreate(dmTask, "dmMotor", 512U, NULL, 32, NULL) != pdPASS)
    debug_panic("DM task creation failed");
}

static void validateConfig(const motor_dm_config_t *config) {
  if ((unsigned)config->bus >= CAN_COUNT)
    debug_panic("Motor bus invalid");
  if (config->direction != 1 && config->direction != -1)
    debug_panic("DM config invalid");
  if (!config->deviceId || config->deviceId > 15U)
    debug_panic("DM config invalid");
  if (config->feedbackId >= 0x7ffU || (unsigned)config->mode > MOTOR_DM_MODE_VELOCITY)
    debug_panic("DM config invalid");
  if (config->protocolPositionMax <= 0.0f || config->protocolVelocityMax <= 0.0f || config->protocolTorqueMax <= 0.0f)
    debug_panic("DM config invalid");
  if (config->velocityLimit <= 0.0f || config->velocityLimit > config->protocolVelocityMax)
    debug_panic("DM config invalid");
  if (config->mode != MOTOR_DM_MODE_VELOCITY) {
    if (config->positionMin >= config->positionMax)
      debug_panic("DM position limits invalid");
    float a = config->direction * config->positionMin + config->zeroPosition;
    float b = config->direction * config->positionMax + config->zeroPosition;
    if (fabsf(a) > config->protocolPositionMax || fabsf(b) > config->protocolPositionMax)
      debug_panic("DM position limits outside protocol range");
  }
  if (config->mode == MOTOR_DM_MODE_MIT) {
    if (config->torqueFeedforwardLimit < 0.0f || config->torqueFeedforwardLimit > config->protocolTorqueMax)
      debug_panic("DM MIT limits invalid");
    if (config->kpLimit < 0.0f || config->kpLimit > MOTOR_DM_KP_MAX)
      debug_panic("DM MIT limits invalid");
    if (config->kdLimit < 0.0f || config->kdLimit > MOTOR_DM_KD_MAX)
      debug_panic("DM MIT limits invalid");
  }
}

static int ready(motor_dm_t *motor) {
  refresh(motor);
  return (motor->phase == MOTOR_DM_READY || motor->phase == MOTOR_DM_ACTIVE) && motor->online &&
         motor->measure.deviceStatus == 1U;
}

static int positionAllowed(motor_dm_t *motor, float position_deg) {
  return position_deg >= motor->config.positionMin && position_deg <= motor->config.positionMax;
}

static int validateMit(motor_dm_t *motor, const motor_dm_command_t *command) {
  const motor_dm_config_t *c = &motor->config;
  if (!positionAllowed(motor, command->position))
    return -1;
  if (fabsf(command->velocity) > c->velocityLimit || fabsf(command->torqueFeedforward) > c->torqueFeedforwardLimit)
    return -1;
  if (command->kp < 0.0f || command->kp > c->kpLimit)
    return -1;
  if (command->kd < 0.0f || command->kd > c->kdLimit)
    return -1;
  /* MIT 极值编码可能与 FF..FB/FC/FD/FE 管理命令重合，禁止把运动目标编码成特殊命令。 */
  float sign = motor->config.direction;
  int reservedCommand =
      encode(sign * command->position + c->zeroPosition, -c->protocolPositionMax, c->protocolPositionMax, 16U) ==
          65535U &&
      encode(sign * command->velocity, -c->protocolVelocityMax, c->protocolVelocityMax, 12U) == 4095U &&
      encode(command->kp, 0.0f, MOTOR_DM_KP_MAX, 12U) == 4095U &&
      encode(command->kd, 0.0f, MOTOR_DM_KD_MAX, 12U) == 4095U &&
      encode(sign * command->torqueFeedforward, -c->protocolTorqueMax, c->protocolTorqueMax, 12U) >= 4091U;
  if (reservedCommand)
    return -1;
  return 0;
}

static int validatePositionVelocity(motor_dm_t *motor, const motor_dm_command_t *command) {
  if (!positionAllowed(motor, command->position))
    return -1;
  if (command->velocityLimit < 0.0f)
    return -1;
  if (command->velocityLimit > motor->config.velocityLimit)
    return -1;
  return 0;
}

static int validateVelocity(motor_dm_t *motor, const motor_dm_command_t *command) {
  if (fabsf(command->velocity) > motor->config.velocityLimit)
    return -1;
  return 0;
}

void motor_dm_create(motor_dm_t *motor, const motor_dm_config_t *config) {
  if (!started)
    debug_panic("DM service not initialized");
  if (!motor || !config)
    debug_panic("DM create invalid");
  validateConfig(config);
  vTaskSuspendAll();
  if (motor->phase != MOTOR_DM_UNREGISTERED)
    debug_panic("DM create invalid");
  if (motorCount == MOTOR_DM_CAPACITY)
    debug_panic("DM motor budget");
  motor->config = *config;
  motor->feedbackWatchdog = watchdog_register(MOTOR_DM_FEEDBACK_TIMEOUT_MS);
  motor->initialResetPending = 1;
  motor->phase = MOTOR_DM_IDLE;
  can_claimEndpoint(config->bus, config->feedbackId, commandId(motor), 0xffU, motor);
  can_reserveLatest(config->bus, commandId(motor));
  can_subscribe(config->bus, config->feedbackId, 0x7ffU, receive, motor);
  motors[motorCount++] = motor;
  (void)xTaskResumeAll();
}

int motor_dm_getMeasure(motor_dm_t *motor, motor_dm_measure_t *out) {
  vTaskSuspendAll();
  require(motor);
  if (!out)
    debug_panic("DM read null");
  refresh(motor);
  int result = motor->online;
  if (result) {
    *out = motor->measure;
  }
  (void)xTaskResumeAll();
  return result;
}

int motor_dm_submit(motor_dm_t *motor, const motor_dm_command_t *command) {
  vTaskSuspendAll();
  require(motor);
  if (!command)
    debug_panic("DM command null");
  if ((unsigned)motor->config.mode > MOTOR_DM_MODE_VELOCITY)
    debug_panic("DM mode invalid");
  if (!ready(motor)) {
    (void)xTaskResumeAll();
    return -1;
  }
  int result = -1;
  switch (motor->config.mode) {
  case MOTOR_DM_MODE_MIT:
    result = validateMit(motor, command);
    break;
  case MOTOR_DM_MODE_POSITION_VELOCITY:
    result = validatePositionVelocity(motor, command);
    break;
  case MOTOR_DM_MODE_VELOCITY:
    result = validateVelocity(motor, command);
    break;
  default:
    debug_panic("DM mode invalid");
    break;
  }
  if (result == 0) {
    motor->command = *command;
    can_cancelLatest(motor->config.bus, commandId(motor));
    motor->phase = MOTOR_DM_ACTIVE;
  }
  (void)xTaskResumeAll();
  return result;
}

int motor_dm_requestEnable(motor_dm_t *motor) {
  vTaskSuspendAll();
  require(motor);
  refresh(motor);
  int result = -1;
  if (enabling(motor->phase) || motor->phase == MOTOR_DM_READY || motor->phase == MOTOR_DM_ACTIVE) {
    result = 0;
  } else if (motor->protocolState == MOTOR_DM_PROTOCOL_VERIFIED && motor->phase == MOTOR_DM_IDLE &&
             !(feedbackUsable(motor) && motor->measure.deviceStatus > 1U)) {
    motor->enableResetPending = motor->online;
    restartVerification(motor);
    beginRequest(motor, MOTOR_DM_ENABLE_PENDING, xTaskGetTickCount());
    result = 0;
  }
  (void)xTaskResumeAll();
  return result;
}

int motor_dm_requestClearFault(motor_dm_t *motor) {
  vTaskSuspendAll();
  require(motor);
  refresh(motor);
  int result = -1;
  if (clearing(motor->phase)) {
    result = 0;
  } else if (feedbackUsable(motor) && motor->measure.deviceStatus != 1U && !enabling(motor->phase) &&
             motor->phase != MOTOR_DM_ACTIVE) {
    beginRequest(motor, MOTOR_DM_CLEAR_PENDING, xTaskGetTickCount());
    result = 0;
  }
  (void)xTaskResumeAll();
  return result;
}

void motor_dm_stop(motor_dm_t *motor) {
  vTaskSuspendAll();
  require(motor);
  beginRequest(motor, MOTOR_DM_DISABLE_PENDING, xTaskGetTickCount());
  (void)xTaskResumeAll();
}

int motor_dm_reset(motor_dm_t *motor) {
  vTaskSuspendAll();
  require(motor);
  refresh(motor);
  motor->online = 0;
  int result = 0;
  if (motor->protocolState == MOTOR_DM_PROTOCOL_MISMATCH || motor->protocolState == MOTOR_DM_PROTOCOL_TIMEOUT) {
    restartVerification(motor);
  }
  if (motor->phase == MOTOR_DM_ACTIVE) {
    beginRequest(motor, MOTOR_DM_DISABLE_PENDING, xTaskGetTickCount());
  } else {
    motor->command = (motor_dm_command_t){0};
    can_cancelLatest(motor->config.bus, commandId(motor));
    if ((motor->phase == MOTOR_DM_IDLE || motor->phase == MOTOR_DM_READY) && feedbackUsable(motor) &&
        motor->measure.deviceStatus <= 1U) {
      motor->measure.accumulatedPosition = 0.0;
      motor->online = 1;
      motor->initialResetPending = 0;
      motor->enableResetPending = 0;
      result = 1;
    }
  }
  (void)xTaskResumeAll();
  return result;
}
