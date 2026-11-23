#ifndef RMCB_REMOTE_KEYBOARD_DECODE_H_
#define RMCB_REMOTE_KEYBOARD_DECODE_H_

#include <stdint.h>

#include "remote/input.h"

static inline remote_keyboard_t decodeKeyboard(uint16_t keys) {
  return (remote_keyboard_t){
      .w = (keys & (1U << 0)) != 0U,
      .s = (keys & (1U << 1)) != 0U,
      .a = (keys & (1U << 2)) != 0U,
      .d = (keys & (1U << 3)) != 0U,
      .shift = (keys & (1U << 4)) != 0U,
      .ctrl = (keys & (1U << 5)) != 0U,
      .q = (keys & (1U << 6)) != 0U,
      .e = (keys & (1U << 7)) != 0U,
      .r = (keys & (1U << 8)) != 0U,
      .f = (keys & (1U << 9)) != 0U,
      .g = (keys & (1U << 10)) != 0U,
      .z = (keys & (1U << 11)) != 0U,
      .x = (keys & (1U << 12)) != 0U,
      .c = (keys & (1U << 13)) != 0U,
      .v = (keys & (1U << 14)) != 0U,
      .b = (keys & (1U << 15)) != 0U,
  };
}

#endif /* RMCB_REMOTE_KEYBOARD_DECODE_H_ */
