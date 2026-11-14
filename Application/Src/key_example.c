#include "key_example.h"

#include <stdbool.h>

#include "core/os.h"
#include "device/key.h"
#include "device/led.h"

#define KEY_EXAMPLE_PERIOD_MS 10U

void key_example_task(void *argument) {
  (void)argument;

  /* LED 开关状态，初始关闭。 */
  bool enabled = false;
  led_off();
  /* 初始消抖电平。 */
  key_state_t previous = key_get();

  for (;;) {
    /* 读取消抖电平，在按下沿切换 LED。 */
    key_state_t now = key_get();
    if (previous == KEY_STATE_UNPASSED && now == KEY_STATE_PASSED) {
      if (enabled) {
        led_off();
        enabled = false;
      } else {
        /* RGB 为 0..255，整体亮度为 0..1。 */
        led_setColor(0U, 255U, 0U, 1.0f);
        enabled = true;
      }
    }
    previous = now;
    /* 轮询间隔 10 ms。 */
    os_delay(KEY_EXAMPLE_PERIOD_MS);
  }
}
