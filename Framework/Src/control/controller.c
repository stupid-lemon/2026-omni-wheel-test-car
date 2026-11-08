#include "control/controller.h"

#include "FreeRTOS.h"
#include "task.h"
#include <stddef.h>

#include "core/dwt.h"
#include "debug/log.h"

#define CONTROLLER_STACK_WORDS 1024U

static controller_t *instances[CONTROLLER_CAPACITY];
static unsigned count;
static bool initialized;
static TaskHandle_t worker;
static uint32_t sequence;

static void requireInit(void) {
  if (!initialized)
    debug_panic("CONTROLLER before init");
}

static void require(const controller_t *controller) {
  requireInit();
  unsigned registered = __atomic_load_n(&count, __ATOMIC_ACQUIRE);
  for (unsigned i = 0; i < registered; ++i) {
    if (instances[i] == controller)
      return;
  }
  debug_panic("CONTROLLER unregistered object");
}

static void requireManager(void) {
  if (xTaskGetCurrentTaskHandle() == worker)
    debug_panic("CONTROLLER management in callback");
}

/* 只清理节点自身数据；设备对象不参与节点生命周期。 */
static bool stopUpdate(controller_t *controller, controller_status_t *status) {
  vTaskSuspendAll();
  controller->referenceValid = false;
  controller->outputValid = false;
  controller->output = 0.0f;
  (void)xTaskResumeAll();
  const controller_config_t *config = &controller->config;
  bool success = !config->stop || config->stop(config->context) == 0;
  if (!success && status->error == CONTROLLER_ERROR_NONE) {
    status->error = CONTROLLER_ERROR_STOP;
  }
  return success;
}

static bool serviceRequest(controller_t *controller) {
  vTaskSuspendAll();
  controller_action_t action = controller->pending;
  controller_status_t status = controller->status;
  (void)xTaskResumeAll();
  if (action == CONTROLLER_ACTION_NONE)
    return false;

  bool success = true;
  if (action == CONTROLLER_ACTION_START) {
    controller->first = true;
    status.state = CONTROLLER_RUNNING;
    controller->outputValid = false;
  } else {
    success = stopUpdate(controller, &status);
    if (!success) {
      status.state = CONTROLLER_FAULT;
    } else if (action == CONTROLLER_ACTION_STOP) {
      if (status.state != CONTROLLER_FAULT) {
        status.state = CONTROLLER_STOPPED;
      }
    } else {
      success = !controller->config.reset || controller->config.reset(controller->config.context) == 0;
      if (success) {
        status.state = CONTROLLER_STOPPED;
        status.error = CONTROLLER_ERROR_NONE;
      } else {
        status.state = CONTROLLER_FAULT;
        if (status.error == CONTROLLER_ERROR_NONE) {
          status.error = CONTROLLER_ERROR_RESET;
        }
        (void)stopUpdate(controller, &status);
      }
    }
  }

  /* 最终状态、诊断、操作结果与槽释放共同发布，执行期间不接受覆盖请求。 */
  status.lastAction = action;
  status.lastActionSucceeded = success;
  status.requestPending = false;
  vTaskSuspendAll();
  controller->status = status;
  controller->pending = CONTROLLER_ACTION_NONE;
  (void)xTaskResumeAll();
  return true;
}

static void process(controller_t *controller, uint32_t currentSequence) {
  uint64_t start_us = dwt_getUs();
  float dt_s =
      controller->first ? CONTROLLER_PERIOD_MS * 0.001f : (float)(start_us - controller->lastComputed_us) * 1e-6f;
  if (dt_s <= 0.0f) {
    dt_s = CONTROLLER_PERIOD_MS * 0.001f;
  }
  controller->first = false;
  controller->lastComputed_us = start_us;
  const controller_cycle_t cycle = {.sequence = currentSequence, .dt_s = dt_s};
  const controller_config_t *config = &controller->config;
  float input = 0.0f;
  float output = 0.0f;
  controller_error_t error = CONTROLLER_ERROR_NONE;
  if (config->pull && config->pull(config->pull_from, &cycle, &input) != 0) {
    error = CONTROLLER_ERROR_PULL;
  } else {
    controller->input = input;
    output = input;
    if (config->update) {
      vTaskSuspendAll();
      float reference = controller->reference;
      uint32_t expiresAt_ms = controller->referenceExpiresAt_ms;
      bool valid = controller->referenceValid;
      (void)xTaskResumeAll();
      bool intervalValid = config->maxInterval_s == 0.0f || dt_s <= config->maxInterval_s;
      if (!valid || (int32_t)(expiresAt_ms - xTaskGetTickCount()) <= 0 || !intervalValid) {
        error = CONTROLLER_ERROR_UPDATE;
      } else if (config->update(config->context, &cycle, reference, input, &output) != 0) {
        error = CONTROLLER_ERROR_UPDATE;
      }
    }
    if (error == CONTROLLER_ERROR_NONE && config->push && config->push(config->push_to, &cycle, output) != 0) {
      error = CONTROLLER_ERROR_PUSH;
    }
  }
  if (error == CONTROLLER_ERROR_NONE) {
    controller->output = output;
    controller->outputValid = true;
  }
  if (error != CONTROLLER_ERROR_NONE) {
    vTaskSuspendAll();
    controller->status.state = CONTROLLER_FAULT;
    if (controller->status.error == CONTROLLER_ERROR_NONE) {
      controller->status.error = error;
    }
    controller_status_t status = controller->status;
    (void)xTaskResumeAll();
    (void)stopUpdate(controller, &status);
    vTaskSuspendAll();
    /* update 停止钩子执行期间业务仍可提交请求，不覆盖新接受的请求标记。 */
    status.requestPending = controller->status.requestPending;
    controller->status = status;
    (void)xTaskResumeAll();
  }
}

static void processCycle(void) {
  /* 指针只追加，数量快照固定本轮成员，新登记实例下一轮可见。 */
  unsigned activeCount = __atomic_load_n(&count, __ATOMIC_ACQUIRE);
  uint32_t handled = 0U;
  uint32_t currentSequence = ++sequence;
  for (unsigned i = 0; i < activeCount; ++i) {
    if (serviceRequest(instances[i])) {
      handled |= UINT32_C(1) << i;
    }
  }
  for (unsigned i = 0; i < activeCount; ++i) {
    controller_t *controller = instances[i];
    vTaskSuspendAll();
    bool active = controller->status.state == CONTROLLER_RUNNING && !controller->status.requestPending;
    (void)xTaskResumeAll();
    if (active && !(handled & (UINT32_C(1) << i))) {
      process(controller, currentSequence);
    }
  }
}

static void thread(void *argument) {
  (void)argument;
  uint32_t next_ms = xTaskGetTickCount();
  for (;;) {
    processCycle();
    next_ms += CONTROLLER_PERIOD_MS;
    uint32_t now_ms = xTaskGetTickCount();
    if ((int32_t)(now_ms - next_ms) > 0) {
      next_ms += ((now_ms - next_ms - 1U) / CONTROLLER_PERIOD_MS + 1U) * CONTROLLER_PERIOD_MS;
    }
    TickType_t waitFrom_ms = xTaskGetTickCount();
    if ((int32_t)(next_ms - waitFrom_ms) > 0) {
      vTaskDelayUntil(&waitFrom_ms, next_ms - waitFrom_ms);
    }
  }
}

void controller_init(void) {
  if (initialized)
    debug_panic("CONTROLLER duplicate init");
  initialized = true;
  if (xTaskCreate(thread, "controller", CONTROLLER_STACK_WORDS, NULL, 32, &worker) != pdPASS)
    debug_panic("CONTROLLER task creation failed");
}

void controller_create(controller_t *controller, const controller_config_t *config) {
  requireInit();
  requireManager();
  if (!controller || !config || !config->name || !config->name[0])
    debug_panic("CONTROLLER invalid config");
  if (!config->pull && !config->update && !config->push)
    debug_panic("CONTROLLER no processing stage");
  if ((!config->pull && config->pull_from) || (!config->push && config->push_to))
    debug_panic("CONTROLLER unused endpoint");
  if (!config->update && (config->context || config->stop || config->reset))
    debug_panic("CONTROLLER lifecycle requires update");
  if (config->maxInterval_s < 0.0f)
    debug_panic("CONTROLLER invalid interval");
  vTaskSuspendAll();
  if (count == CONTROLLER_CAPACITY)
    debug_panic("CONTROLLER capacity exhausted");
  for (unsigned i = 0; i < count; ++i) {
    if (instances[i] == controller)
      debug_panic("CONTROLLER duplicate object");
  }
  *controller = (controller_t){.config = *config, .first = true};
  unsigned index = count;
  instances[index] = controller;
  __atomic_store_n(&count, index + 1U, __ATOMIC_RELEASE);
  (void)xTaskResumeAll();
}

static int request(controller_t *controller, controller_action_t action) {
  require(controller);
  requireManager();
  vTaskSuspendAll();
  bool allowed = !controller->status.requestPending;
  if (allowed && action == CONTROLLER_ACTION_START) {
    allowed = controller->status.state == CONTROLLER_STOPPED;
  }
  if (allowed && action == CONTROLLER_ACTION_RESET) {
    allowed = controller->status.state != CONTROLLER_RUNNING;
  }
  if (allowed) {
    controller->pending = action;
    controller->status.requestPending = true;
  }
  (void)xTaskResumeAll();
  return allowed ? 0 : -1;
}

int controller_start(controller_t *controller) { return request(controller, CONTROLLER_ACTION_START); }

int controller_stop(controller_t *controller) { return request(controller, CONTROLLER_ACTION_STOP); }

int controller_reset(controller_t *controller) { return request(controller, CONTROLLER_ACTION_RESET); }

void controller_setReference(controller_t *controller, float value, uint32_t expiresAt_ms) {
  require(controller);
  requireManager();
  if (!controller->config.update)
    debug_panic("CONTROLLER reference requires update");
  vTaskSuspendAll();
  controller->reference = value;
  controller->referenceExpiresAt_ms = expiresAt_ms;
  controller->referenceValid = true;
  (void)xTaskResumeAll();
}

void controller_clearReference(controller_t *controller) {
  require(controller);
  requireManager();
  if (!controller->config.update)
    debug_panic("CONTROLLER reference requires update");
  vTaskSuspendAll();
  controller->referenceValid = false;
  (void)xTaskResumeAll();
}

int controller_pullOutput(void *from, const controller_cycle_t *cycle, float *input) {
  controller_t *controller = from;
  require(controller);
  if (!cycle || !input)
    debug_panic("CONTROLLER invalid output read");
  if (xTaskGetCurrentTaskHandle() != worker)
    debug_panic("CONTROLLER output read outside control thread");
  vTaskSuspendAll();
  bool valid =
      controller->outputValid && controller->status.state == CONTROLLER_RUNNING && !controller->status.requestPending;
  if (valid) {
    *input = controller->output;
  }
  (void)xTaskResumeAll();
  return valid ? 0 : -1;
}
