#ifndef RMCB_REMOTE_INPUT_H_
#define RMCB_REMOTE_INPUT_H_

/** 二态开关，0 为关闭或松开，1 为开启或按下。 */
typedef unsigned char remote_switch_t;

/** 三档拨杆的位置。 */
typedef enum {
  REMOTE_TRISWITCH_UP,     /**< 上档。 */
  REMOTE_TRISWITCH_MIDDLE, /**< 中档。 */
  REMOTE_TRISWITCH_DOWN,   /**< 下档。 */
} remote_triswitch_t;

/** 键盘按键，1 表示按下。 */
typedef struct {
  remote_switch_t w : 1;
  remote_switch_t s : 1;
  remote_switch_t a : 1;
  remote_switch_t d : 1;
  remote_switch_t shift : 1;
  remote_switch_t ctrl : 1;
  remote_switch_t q : 1;
  remote_switch_t e : 1;
  remote_switch_t r : 1;
  remote_switch_t f : 1;
  remote_switch_t g : 1;
  remote_switch_t z : 1;
  remote_switch_t x : 1;
  remote_switch_t c : 1;
  remote_switch_t v : 1;
  remote_switch_t b : 1;
} remote_keyboard_t;

#endif /* RMCB_REMOTE_INPUT_H_ */
