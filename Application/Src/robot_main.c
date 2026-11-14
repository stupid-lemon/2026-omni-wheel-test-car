#include "robot_main.h"

#include "key_example.h"
#include "motor_example.h"
#include "pid_example.h"
#include <stddef.h>

#include "core/os.h"
#include "motor/service.h"

#define ROBOT_MAIN_IDLE_MS 1000U

void robot_main(void *args) {
  (void)args;

  /* 初始化电机服务。 */
  motor_init();

  /* 创建三个示例任务；栈大小单位为 32 位字。 */
  os_createTask("pidExample", pid_example_task, NULL, 256U, OS_PRIORITY_NORMAL);
  os_createTask("motorExample", motor_example_task, NULL, 512U, OS_PRIORITY_NORMAL);
  os_createTask("keyExample", key_example_task, NULL, 256U, OS_PRIORITY_NORMAL);

  /* 入口常驻等待。 */
  for (;;) {
    os_delay(ROBOT_MAIN_IDLE_MS);
  }
}
