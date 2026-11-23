#include "control/controller.h"

#include "FreeRTOS.h"
#include "task.h"
#include <stddef.h>

#include "core/dwt.h"
#include "debug/panic.h"

#define CONTROLLER_NO_COMPUTATION UINT64_MAX

static controller_t *instances[CONTROLLER_CAPACITY];
static unsigned count;
static int initialized;
static TaskHandle_t worker;
static controller_t *executing;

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

static int runHook(controller_hook_f func, void *context) {
  return !func || func(context) == 0;
}

static controller_t *pushTarget(const controller_config_t *config) {
  return config->push.func == controller_pushOutput ? config->push.context : NULL;
}

static int stopStages(controller_t *controller, controller_status_t *status) {
  vTaskSuspendAll();
  controller->referenceValid = 0;
  controller->lastComputed_us = CONTROLLER_NO_COMPUTATION;
  controller->output = 0.0f;
  (void)xTaskResumeAll();
  const controller_config_t *config = &controller->config;
  controller_t *target = pushTarget(config);
  int success = !target || stopStages(target, status);
  success &= runHook(config->push.stop, config->push.context);
  success &= runHook(config->update.stop, config->update.context);
  success &= runHook(config->pull.stop, config->pull.context);
  unsigned registered = __atomic_load_n(&count, __ATOMIC_ACQUIRE);
  for (unsigned i = 0; i < registered; ++i) {
    controller_t *child = instances[i];
    if (child != target && child->owner == controller)
      success &= stopStages(child, status);
  }
  if (!success && status->error == CONTROLLER_ERROR_NONE) {
    status->error = CONTROLLER_ERROR_STOP;
  }
  return success;
}

static int resetStages(controller_t *controller) {
  const controller_config_t *config = &controller->config;
  controller_t *target = pushTarget(config);
  int success = 1;
  unsigned registered = __atomic_load_n(&count, __ATOMIC_ACQUIRE);
  for (unsigned i = 0; i < registered; ++i) {
    controller_t *child = instances[i];
    if (child != target && child->owner == controller)
      success &= resetStages(child);
  }
  success &= runHook(config->pull.reset, config->pull.context);
  success &= runHook(config->update.reset, config->update.context);
  success &= runHook(config->push.reset, config->push.context);
  if (target)
    success &= resetStages(target);
  return success;
}

static int serviceRequest(controller_t *controller) {
  vTaskSuspendAll();
  controller_status_t status = controller->status;
  controller_action_t action = status.pendingAction;
  (void)xTaskResumeAll();
  if (action == CONTROLLER_ACTION_NONE)
    return 0;

  int success = 1;
  if (action == CONTROLLER_ACTION_START) {
    controller->lastComputed_us = CONTROLLER_NO_COMPUTATION;
    status.state = CONTROLLER_RUNNING;
  } else {
    success = stopStages(controller, &status);
    if (!success) {
      status.state = CONTROLLER_FAULT;
    } else if (action == CONTROLLER_ACTION_STOP) {
      if (status.state != CONTROLLER_FAULT) {
        status.state = CONTROLLER_STOPPED;
      }
    } else {
      success = resetStages(controller);
      if (success) {
        status.state = CONTROLLER_STOPPED;
        status.error = CONTROLLER_ERROR_NONE;
      } else {
        status.state = CONTROLLER_FAULT;
        if (status.error == CONTROLLER_ERROR_NONE) {
          status.error = CONTROLLER_ERROR_RESET;
        }
        (void)stopStages(controller, &status);
      }
    }
  }

  /* 最终状态、诊断、操作结果与槽释放共同发布，执行期间不接受覆盖请求。 */
  status.lastAction = action;
  status.lastActionSucceeded = success;
  status.pendingAction = CONTROLLER_ACTION_NONE;
  vTaskSuspendAll();
  controller->status = status;
  (void)xTaskResumeAll();
  return 1;
}

static controller_error_t runStages(controller_t *controller, float dt_s, float reference, int valid) {
  const controller_config_t *config = &controller->config;
  float input = 0.0f;
  if (config->pull.func && config->pull.func(config->pull.context, dt_s, &input) != 0)
    return CONTROLLER_ERROR_PULL;

  controller->input = input;
  float output = input;
  if (config->update.func) {
    if (!valid ||
        config->update.func(config->update.context, dt_s, reference, input, &output) != 0)
      return CONTROLLER_ERROR_UPDATE;
  }
  if (config->push.func && config->push.func(config->push.context, dt_s, output) != 0)
    return CONTROLLER_ERROR_PUSH;

  controller->output = output;
  return CONTROLLER_ERROR_NONE;
}

int controller_pullOutput(controller_t *controller, float dt_s, float target, float *output) {
  require(controller);
  if (xTaskGetCurrentTaskHandle() != worker || !executing || controller->owner != executing || !output)
    debug_panic("CONTROLLER invalid passive execution");
  controller_t *parent = executing;
  executing = controller;
  controller_error_t error = runStages(controller, dt_s, target, 1);
  executing = parent;
  if (error != CONTROLLER_ERROR_NONE)
    return -1;

  *output = controller->output;
  return 0;
}

int controller_pushOutput(void *context, float dt_s, float reference) {
  float output;
  return controller_pullOutput(context, dt_s, reference, &output);
}

static void process(controller_t *controller) {
  uint64_t start_us = dwt_getUs();
  float dt_s = CONTROLLER_PERIOD_MS * 0.001f;
  if (controller->lastComputed_us != CONTROLLER_NO_COMPUTATION && start_us != controller->lastComputed_us) {
    dt_s = (float)(start_us - controller->lastComputed_us) * 1e-6f;
  }
  float reference = 0.0f;
  int valid = 1;
  if (controller->config.update.func) {
    vTaskSuspendAll();
    reference = controller->reference;
    valid = controller->referenceValid;
    (void)xTaskResumeAll();
  }
  executing = controller;
  controller_error_t error = runStages(controller, dt_s, reference, valid);
  executing = NULL;
  if (error == CONTROLLER_ERROR_NONE) {
    controller->lastComputed_us = start_us;
  }
  if (error != CONTROLLER_ERROR_NONE) {
    vTaskSuspendAll();
    controller->status.state = CONTROLLER_FAULT;
    if (controller->status.error == CONTROLLER_ERROR_NONE) {
      controller->status.error = error;
    }
    controller_status_t status = controller->status;
    (void)xTaskResumeAll();
    (void)stopStages(controller, &status);
    vTaskSuspendAll();
    /* 停止钩子执行期间业务仍可提交请求，保留新接受的请求。 */
    status.pendingAction = controller->status.pendingAction;
    controller->status = status;
    (void)xTaskResumeAll();
  }
}

static void processCycle(void) {
  /* 指针只追加，数量快照固定本轮成员，新登记实例下一轮可见。 */
  unsigned activeCount = __atomic_load_n(&count, __ATOMIC_ACQUIRE);
  uint32_t handled = 0U;
  for (unsigned i = 0; i < activeCount; ++i) {
    if (serviceRequest(instances[i])) {
      handled |= UINT32_C(1) << i;
    }
  }
  for (unsigned i = 0; i < activeCount; ++i) {
    controller_t *controller = instances[i];
    vTaskSuspendAll();
    int active = controller->status.state == CONTROLLER_RUNNING &&
                 controller->status.pendingAction == CONTROLLER_ACTION_NONE;
    (void)xTaskResumeAll();
    if (active && !(handled & (UINT32_C(1) << i))) {
      process(controller);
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
  initialized = 1;
  if (xTaskCreate(thread, "controller", 1024U, NULL, 32, &worker) != pdPASS)
    debug_panic("CONTROLLER task creation failed");
}

void controller_create(controller_t *controller, const controller_config_t *config) {
  requireInit();
  requireManager();
  if (!controller || !config)
    debug_panic("CONTROLLER invalid config");
  if (!config->pull.func && !config->update.func && !config->push.func)
    debug_panic("CONTROLLER no processing stage");
  if ((!config->pull.func && (config->pull.context || config->pull.stop || config->pull.reset)) ||
      (!config->update.func &&
       (config->update.context || config->update.stop || config->update.reset)) ||
      (!config->push.func && (config->push.context || config->push.stop || config->push.reset)))
    debug_panic("CONTROLLER stage config requires callback");
  controller_t *target = pushTarget(config);
  if (config->push.func == controller_pushOutput)
    require(target);
  vTaskSuspendAll();
  if (count == CONTROLLER_CAPACITY)
    debug_panic("CONTROLLER capacity exhausted");
  for (unsigned i = 0; i < count; ++i) {
    if (instances[i] == controller)
      debug_panic("CONTROLLER duplicate object");
  }
  if (target && (target->owner || target->status.state != CONTROLLER_STOPPED ||
                 target->status.pendingAction != CONTROLLER_ACTION_NONE))
    debug_panic("CONTROLLER passive node unavailable");
  if (target)
    target->owner = controller;
  *controller = (controller_t){.config = *config, .lastComputed_us = CONTROLLER_NO_COMPUTATION};
  unsigned index = count;
  instances[index] = controller;
  __atomic_store_n(&count, index + 1U, __ATOMIC_RELEASE);
  (void)xTaskResumeAll();
}

void controller_attach(controller_t *controller, controller_t *passive) {
  require(controller);
  require(passive);
  requireManager();

  vTaskSuspendAll();
  if (controller == passive || controller->owner || passive->owner ||
      controller->status.state != CONTROLLER_STOPPED || passive->status.state != CONTROLLER_STOPPED ||
      controller->status.pendingAction != CONTROLLER_ACTION_NONE ||
      passive->status.pendingAction != CONTROLLER_ACTION_NONE)
    debug_panic("CONTROLLER passive node unavailable");
  passive->owner = controller;
  (void)xTaskResumeAll();
}

/* 调用方持有调度锁。 */
static void storeReference(controller_t *controller, float value) {
  controller->reference = value;
  controller->referenceValid = 1;
}

static int request(controller_t *controller, controller_action_t action, float reference) {
  require(controller);
  requireManager();
  vTaskSuspendAll();
  int allowed = !controller->owner && controller->status.pendingAction == CONTROLLER_ACTION_NONE;
  if (allowed && action == CONTROLLER_ACTION_START) {
    allowed = controller->status.state == CONTROLLER_STOPPED;
  }
  if (allowed && action == CONTROLLER_ACTION_RESET) {
    allowed = controller->status.state != CONTROLLER_RUNNING;
  }
  if (allowed) {
    if (action == CONTROLLER_ACTION_START && controller->config.update.func) {
      storeReference(controller, reference);
    }
    controller->status.pendingAction = action;
  }
  (void)xTaskResumeAll();
  return allowed ? 0 : -1;
}

int controller_start(controller_t *controller, float reference) {
  return request(controller, CONTROLLER_ACTION_START, reference);
}

int controller_stop(controller_t *controller) {
  return request(controller, CONTROLLER_ACTION_STOP, 0.0f);
}

int controller_reset(controller_t *controller) {
  return request(controller, CONTROLLER_ACTION_RESET, 0.0f);
}

void controller_setReference(controller_t *controller, float value) {
  require(controller);
  requireManager();
  if (!controller->config.update.func)
    debug_panic("CONTROLLER reference requires update");
  vTaskSuspendAll();
  storeReference(controller, value);
  (void)xTaskResumeAll();
}

int controller_readOutput(void *context, float dt_s, float *output) {
  (void)dt_s;
  controller_t *controller = context;
  require(controller);
  if (!output)
    debug_panic("CONTROLLER invalid output read");
  if (xTaskGetCurrentTaskHandle() != worker)
    debug_panic("CONTROLLER output read outside control thread");
  vTaskSuspendAll();
  int valid = controller->lastComputed_us != CONTROLLER_NO_COMPUTATION &&
              controller->status.state == CONTROLLER_RUNNING &&
              controller->status.pendingAction == CONTROLLER_ACTION_NONE;
  if (valid) {
    *output = controller->output;
  }
  (void)xTaskResumeAll();
  return valid ? 0 : -1;
}
