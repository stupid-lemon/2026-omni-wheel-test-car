#include "debug/log.h"

#include "FreeRTOS.h"
#include "SEGGER_RTT.h"
#include "task.h"
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "core/panic.h"

/* 前缀和正文复用固定静态缓冲，以 snprintf/vsnprintf 格式化并分别写 RTT。
 * panic 输出后复制正文到内部 volatile 固定记录，再将格式化缓冲正文传给 panic_；不动态分配或公开记录。 */
#define DEBUG_FORMAT_SIZE 128U

#define DEBUG_PANIC_FILE_SIZE 32U
#define DEBUG_PANIC_FUNC_SIZE 32U
#define DEBUG_PANIC_MESSAGE_SIZE DEBUG_FORMAT_SIZE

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
static char formatBuffer[DEBUG_FORMAT_SIZE];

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

static size_t formattedLength(int result) {
  if (result < 0)
    return 0U;

  if ((size_t)result >= sizeof(formatBuffer))
    return sizeof(formatBuffer) - 1U;
  else
    return (size_t)result;
}

static int writeMessage(uint32_t tick_ms, const char *level, int line, const char *file, const char *func,
                        const char *format, va_list arguments, int newline) {
  /* 先输出调用位置，再复用同一缓冲格式化正文。 */
  int prefixResult = snprintf(formatBuffer, sizeof(formatBuffer), "[%lu][%s] %s:%d %s:\n", (unsigned long)tick_ms,
                              level, baseName(file), line, func ? func : "?");
  size_t prefixLength = formattedLength(prefixResult);
  unsigned prefixWritten = SEGGER_RTT_Write(0, formatBuffer, (unsigned)prefixLength);

  formatBuffer[0] = '\0';
  int bodyResult = vsnprintf(formatBuffer, sizeof(formatBuffer), format, arguments);
  if (bodyResult < 0) {
    formatBuffer[0] = '\0';
  }
  size_t bodyLength = formattedLength(bodyResult);
  unsigned bodyWritten = SEGGER_RTT_Write(0, formatBuffer, (unsigned)bodyLength);
  unsigned newlineWritten = newline ? SEGGER_RTT_Write(0, "\n", 1U) : 0U;

  /* 截断、格式化失败和 RTT 未完整接收统一报告失败。 */
  bool prefixFailed = prefixResult < 0 || (size_t)prefixResult >= sizeof(formatBuffer);
  bool bodyFailed = bodyResult < 0 || bodyResult >= (int)sizeof(formatBuffer);
  bool incomplete = prefixWritten != prefixLength || bodyWritten != bodyLength;
  bool newlineFailed = newline && newlineWritten != 1U;
  if (prefixFailed || bodyFailed || incomplete || newlineFailed)
    return -1;
  else
    return (int)(prefixWritten + bodyWritten + newlineWritten);
}

int debug_log_(int line, const char *file, const char *func, const char *format, ...) {
  va_list arguments;
  va_start(arguments, format);
  int result = writeMessage(xTaskGetTickCount(), "LOG", line, file, func, format, arguments, 0);
  va_end(arguments);
  return result;
}

void debug_panic_(int line, const char *file, const char *func, const char *format, ...) {
  /* 保存当前调用位置，记录布局只供调试器观察。 */
  copyText(panicInfo.file, sizeof(panicInfo.file), baseName(file));
  copyText(panicInfo.func, sizeof(panicInfo.func), func);
  panicInfo.line = line;
  panicInfo.tick_ms = xTaskGetTickCount();

  va_list arguments;
  va_start(arguments, format);
  (void)writeMessage(panicInfo.tick_ms, "PANIC", line, file, func, format, arguments, 1);
  va_end(arguments);

  /* 保留格式化正文后进入底层停机入口。 */
  copyText(panicInfo.message, sizeof(panicInfo.message), formatBuffer);
  panicInfo.active = 1;
  panic_(line, file, func, formatBuffer);
}
