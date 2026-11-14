#include "pid_example.h"

#include "algorithm/pid.h"
#include "core/os.h"

#define PID_EXAMPLE_PERIOD_MS 1U
/* 固定仿真步长，s。 */
#define PID_EXAMPLE_DT_S 0.001f
#define PID_EXAMPLE_AMPLITUDE 1.0f
#define PID_EXAMPLE_HALF_PERIOD_MS 1000U
#define PID_EXAMPLE_TIME_CONSTANT_S 0.1f

/* PID 状态、目标、模拟测量与控制输出。 */
pid_t pid;
float target;
float measurement;
float output;

/* PI 参数、输出限幅和积分限幅。 */
const pid_config_t pidConfig = {
    .kp = 1.0f,
    .ki = 5.0f,
    .outputMin = -2.0f,
    .outputMax = 2.0f,
    .integralLimit = {
        .enabled = true,
        .min = -2.0f,
        .max = 2.0f,
    },
};

void pid_example_task(void *argument) {
  (void)argument;
  /* 创建 PID，清除控制历史。 */
  pid_create(&pid, &pidConfig);

  for (;;) {
    /* 目标为 ±1 方波，每 1000 ms 翻转。 */
    if ((os_getTime() / PID_EXAMPLE_HALF_PERIOD_MS) % 2U == 0U) {
      target = PID_EXAMPLE_AMPLITUDE;
    } else {
      target = -PID_EXAMPLE_AMPLITUDE;
    }
    /* 输入目标、测量和步长，计算控制输出。 */
    output = pid_step(&pid, target, measurement, PID_EXAMPLE_DT_S);
    /* 更新无量纲一阶模型，时间常数 0.1 s。 */
    measurement += (output - measurement) * PID_EXAMPLE_DT_S / PID_EXAMPLE_TIME_CONSTANT_S;
    os_delay(PID_EXAMPLE_PERIOD_MS);
  }
}
