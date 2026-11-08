#include "core/panic.h"

#include "cmsis_compiler.h"

void panic_(int line, const char *file, const char *func, const char *message) {
  (void)line;
  (void)file;
  (void)func;
  (void)message;
  __disable_irq();
  for (;;) {
  }
}
