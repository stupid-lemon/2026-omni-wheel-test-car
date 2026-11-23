#include "debug/panic.h"

#include "FreeRTOS.h"
#include "task.h"
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "core/panic.h"
#include "device/led.h"

#define DEBUG_PANIC_FILE_SIZE 32U
#define DEBUG_PANIC_FUNC_SIZE 32U
#define DEBUG_PANIC_MESSAGE_SIZE 128U

/** 供调试器观察的内部 panic 记录。 */
typedef struct {
  uint32_t tick_ms;                       /**< 记录时的启动毫秒数，32 位回绕。 */
  int line;                               /**< 调用位置的源文件行号。 */
  uint8_t active;                         /**< 记录是否已填充。 */
  char file[DEBUG_PANIC_FILE_SIZE];       /**< 截断并以空字符终止的文件名。 */
  char func[DEBUG_PANIC_FUNC_SIZE];       /**< 截断并以空字符终止的函数名。 */
  char message[DEBUG_PANIC_MESSAGE_SIZE]; /**< 截断并以空字符终止的格式化正文。 */
} debug_panic_info_t;

static volatile debug_panic_info_t panicInfo;
static char formatBuffer[DEBUG_PANIC_MESSAGE_SIZE];

static void copyText(volatile char *destination, size_t capacity, const char *source) {
  const char *text = source ? source : "";
  size_t length = 0;
  while (length + 1U < capacity && text[length]) {
    ++length;
  }
  for (size_t i = 0; i < length; ++i) {
    destination[i] = text[i];
  }
  destination[length] = '\0';
}

static const char *baseName(const char *file) {
  const char *name = file ? file : "?";
  for (const char *cursor = name; *cursor; ++cursor) {
    if (*cursor == '/' || *cursor == '\\') {
      name = cursor + 1;
    }
  }

  return name;
}

void debug_panic_(int line, const char *file, const char *func, const char *format, ...) {
  /* 保存当前调用位置，记录布局只供调试器观察。 */
  copyText(panicInfo.file, sizeof(panicInfo.file), baseName(file));
  copyText(panicInfo.func, sizeof(panicInfo.func), func);
  panicInfo.line = line;
  panicInfo.tick_ms = xTaskGetTickCount();

  va_list arguments;
  va_start(arguments, format);
  int result = vsnprintf(formatBuffer, sizeof(formatBuffer), format, arguments);
  va_end(arguments);

  if (result < 0) {
    formatBuffer[0] = '\0';
  }
  copyText(panicInfo.message, sizeof(panicInfo.message), formatBuffer);
  panicInfo.active = 1;
  /* 保持调度暂停，确保其他任务在最终停机前不能覆盖红灯。 */
  vTaskSuspendAll();
  led_setColor(255U, 0U, 0U, 1.0f);
  panic_(line, file, func, formatBuffer);
}
