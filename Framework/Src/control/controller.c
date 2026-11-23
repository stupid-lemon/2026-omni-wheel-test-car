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

static int isBoundDownstream(const controller_t *controller) {
  for (unsigned i = 0; i < count; ++i) {
    if (pushTarget(&instances[i]->config) == controller)
      return 1;
  }
  return 0;
}

static int stopStages(controller_t *controller) {
  vTaskSuspendAll();
  controller->reference = 0.0f;
  controller->lastComputed_us = CONTROLLER_NO_COMPUTATION;
  controller->output = 0.0f;
  (void)xTaskResumeAll();
  const controller_config_t *config = &controller->config;
  controller_t *target = pushTarget(config);
  int success = !target || config->push.stop == controller_stop || stopStages(target);
  success &= runHook(config->push.stop, config->push.context);
  success &= runHook(config->update.stop, config->update.context);
  success &= runHook(config->pull.stop, config->pull.context);
  return success;
}

static int resetStages(controller_t *controller) {
  const controller_config_t *config = &controller->config;
  controller_t *target = pushTarget(config);
  int success = 1;
  success &= runHook(config->pull.reset, config->pull.context);
  success &= runHook(config->update.reset, config->update.context);
  success &= runHook(config->push.reset, config->push.context);
  if (target && config->push.reset != controller_reset)
    success &= resetStages(target);
  return success;
}

static int runStages(controller_t *controller, float dt_s, float reference) {
  const controller_config_t *config = &controller->config;
  float input = 0.0f;
  if (config->pull.func && config->pull.func(config->pull.context, dt_s, &input) != 0)
    return 0;

  controller->input = input;
  float output = input;
  if (config->update.func) {
    if (config->update.func(config->update.context, dt_s, reference, input, &output) != 0)
      return 0;
  }
  if (config->push.func && config->push.func(config->push.context, dt_s, output) != 0)
    return 0;

  controller->output = output;
  return 1;
}

int controller_pullOutput(controller_t *controller, float dt_s, float target, float *output) {
  require(controller);
  if (xTaskGetCurrentTaskHandle() != worker || !executing || !output ||
      pushTarget(&executing->config) != controller)
    debug_panic("CONTROLLER invalid passive execution");
  if (controller->state == CONTROLLER_STOPPED)
    controller->state = CONTROLLER_PASSIVE;
  else if (controller->state != CONTROLLER_PASSIVE)
    return -1;

  controller_t *parent = executing;
  executing = controller;
  int success = runStages(controller, dt_s, target);
  executing = parent;
  if (!success)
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
  if (controller->config.update.func) {
    vTaskSuspendAll();
    reference = controller->reference;
    (void)xTaskResumeAll();
  }
  executing = controller;
  int success = runStages(controller, dt_s, reference);
  executing = NULL;
  if (success) {
    controller->lastComputed_us = start_us;
  } else {
    vTaskSuspendAll();
    controller->state = CONTROLLER_FAULT;
    (void)xTaskResumeAll();
    (void)stopStages(controller);
  }
}

static void processCycle(void) {
  /* 指针只追加，数量快照固定本轮成员，新登记实例下一轮可见。 */
  unsigned activeCount = __atomic_load_n(&count, __ATOMIC_ACQUIRE);
  for (unsigned i = 0; i < activeCount; ++i) {
    controller_t *controller = instances[i];
    vTaskSuspendAll();
    controller_state_t state = controller->state;
    (void)xTaskResumeAll();

    if (state == CONTROLLER_STOPPING || state == CONTROLLER_RESETTING) {
      int success = stopStages(controller);
      if (success && state == CONTROLLER_RESETTING && !resetStages(controller)) {
        success = 0;
        (void)stopStages(controller);
      }
      vTaskSuspendAll();
      if (!success)
        controller->state = CONTROLLER_FAULT;
      else if (state == CONTROLLER_RESETTING)
        controller->state = CONTROLLER_RUNNING;
      else
        controller->state = CONTROLLER_STOPPED;
      (void)xTaskResumeAll();
    } else if (state == CONTROLLER_RUNNING) {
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
  if (target && (isBoundDownstream(target) || target->state != CONTROLLER_STOPPED))
    debug_panic("CONTROLLER passive node unavailable");
  *controller = (controller_t){.config = *config, .lastComputed_us = CONTROLLER_NO_COMPUTATION};
  unsigned index = count;
  instances[index] = controller;
  __atomic_store_n(&count, index + 1U, __ATOMIC_RELEASE);
  (void)xTaskResumeAll();
}

int controller_start(controller_t *controller, float reference) {
  require(controller);
  requireManager();
  vTaskSuspendAll();
  int allowed = controller->state == CONTROLLER_STOPPED && !isBoundDownstream(controller);
  if (allowed) {
    controller->reference = reference;
    controller->lastComputed_us = CONTROLLER_NO_COMPUTATION;
    controller->state = CONTROLLER_RUNNING;
  }
  (void)xTaskResumeAll();
  return allowed ? 0 : -1;
}

static void requireCascadeTarget(controller_t *controller) {
  vTaskSuspendAll();
  int allowed = (controller->state == CONTROLLER_STOPPED || controller->state == CONTROLLER_PASSIVE) &&
                isBoundDownstream(controller);
  (void)xTaskResumeAll();
  if (!allowed)
    debug_panic("CONTROLLER invalid cascade target");
}

int controller_stop(void *context) {
  controller_t *controller = context;
  require(controller);
  if (xTaskGetCurrentTaskHandle() == worker) {
    requireCascadeTarget(controller);
    return stopStages(controller) ? 0 : -1;
  }
  vTaskSuspendAll();
  int allowed = 0;
  if (controller->state == CONTROLLER_RUNNING) {
    controller->state = CONTROLLER_STOPPING;
    allowed = 1;
  } else if (controller->state == CONTROLLER_STOPPED) {
    allowed = !isBoundDownstream(controller);
  }
  (void)xTaskResumeAll();
  return allowed ? 0 : -1;
}

int controller_reset(void *context) {
  controller_t *controller = context;
  require(controller);
  if (xTaskGetCurrentTaskHandle() == worker) {
    requireCascadeTarget(controller);
    return resetStages(controller) ? 0 : -1;
  }
  vTaskSuspendAll();
  int allowed = (controller->state == CONTROLLER_STOPPED || controller->state == CONTROLLER_FAULT) &&
                !isBoundDownstream(controller);
  if (allowed)
    controller->state = CONTROLLER_RESETTING;
  (void)xTaskResumeAll();
  return allowed ? 0 : -1;
}

void controller_setReference(controller_t *controller, float value) {
  require(controller);
  requireManager();
  if (!controller->config.update.func)
    debug_panic("CONTROLLER reference requires update");
  vTaskSuspendAll();
  controller->reference = value;
  (void)xTaskResumeAll();
}
