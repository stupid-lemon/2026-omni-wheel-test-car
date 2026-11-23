#include "robot_main.h"

#include "daemon/daemon.h"

void robot_main(void *args) {
  (void)args;
  daemon_run();
}
