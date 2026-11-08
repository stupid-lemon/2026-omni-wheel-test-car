#include "robot_main.h"

#include "core/os.h"

#define ROBOT_MAIN_IDLE_MS 1000U

void robot_main(void *args) {
  (void)args;

  for (;;) {
    os_delay(ROBOT_MAIN_IDLE_MS);
  }
}
