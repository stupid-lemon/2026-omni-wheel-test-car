#include "motor_example.h"

#include "core/os.h"
#include "motor/dji.h"

#define MOTOR_EXAMPLE_PERIOD_MS 1U
/* 目标电流，A。 */
#define MOTOR_EXAMPLE_CURRENT_A 0.5f

/* 电机对象与最近有效的测量快照。 */
motor_dji_t motor;
motor_dji_measure_t measure;

/* CAN1、ID 1 的 M3508；正方向，减速比 19，软件零位 0 deg。 */
static const motor_dji_config_t motorConfig = {
    .bus = CAN_1,
    .deviceId = 1,
    .model = MOTOR_DJI_M3508,
    .direction = 1,
    .reductionRatio = 19.0f,
};

void motor_example_task(void *argument) {
  (void)argument;
  /* 登记电机；首帧有效反馈自动建立累计零点。 */
  motor_dji_create(&motor, &motorConfig);

  for (;;) {
    /* 读取有效运动测量；失败保留上次快照。 */
    if (motor_dji_getMeasure(&motor, &measure)) {
      /* 输出轴位置 deg、速度 deg/s、reset 后累计位移 deg。 */
      float position = measure.position;
      float velocity = measure.velocity;
      float totalPosition = measure.totalPosition;
      /* 设置电流；目标有效期 20 ms，离线或超限时忽略。 */
      motor_dji_setCurrent(&motor, MOTOR_EXAMPLE_CURRENT_A);
    } else {
      /* 清零目标；运行故障后须显式 reset。 */
      motor_dji_stop(&motor);
    }
    os_delay(MOTOR_EXAMPLE_PERIOD_MS);
  }
}
