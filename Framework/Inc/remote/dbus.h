/**
 * @file remote/dbus.h
 * @brief DBUS 遥控共享数据接口。
 */

#ifndef RMCB_REMOTE_DBUS_H_
#define RMCB_REMOTE_DBUS_H_

#include "remote/remote.h"

/** DBUS 协议虚表，将其地址传给 remote_init。 */
extern const remote_protocol_t remote_dbus_protocol;

/* 接收机模拟通道归一化使用的协议行程。 */
/** 协议模拟通道下端值。 */
#define REMOTE_DBUS_CHANNEL_MIN 364U
/** 协议模拟通道中心值。 */
#define REMOTE_DBUS_CHANNEL_CENTER 1024
/** 协议模拟通道上端值。 */
#define REMOTE_DBUS_CHANNEL_MAX 1684U
/** 中心到端点的归一化行程。 */
#define REMOTE_DBUS_CHANNEL_HALF_RANGE 660.0f

/** DBUS 左右三档开关索引。 */
typedef enum {
  REMOTE_DBUS_SWITCH_L,     /**< 左侧开关索引。 */
  REMOTE_DBUS_SWITCH_R,     /**< 右侧开关索引。 */
  REMOTE_DBUS_SWITCH_COUNT, /**< 开关数量，不是有效索引。 */
} remote_dbus_switch_id_t;

/** DBUS 三档开关位置。 */
typedef enum {
  REMOTE_DBUS_SWITCH_UP,     /**< 上档。 */
  REMOTE_DBUS_SWITCH_MIDDLE, /**< 中档。 */
  REMOTE_DBUS_SWITCH_DOWN,   /**< 下档。 */
} remote_dbus_switch_t;

/** DBUS 键盘按键状态；true 表示按下。 */
typedef struct {
  bool w;     /**< W 键是否按下。 */
  bool s;     /**< S 键是否按下。 */
  bool a;     /**< A 键是否按下。 */
  bool d;     /**< D 键是否按下。 */
  bool shift; /**< SHIFT 键是否按下。 */
  bool ctrl;  /**< CTRL 键是否按下。 */
  bool q;     /**< Q 键是否按下。 */
  bool e;     /**< E 键是否按下。 */
  bool r;     /**< R 键是否按下。 */
  bool f;     /**< F 键是否按下。 */
  bool g;     /**< G 键是否按下。 */
  bool z;     /**< Z 键是否按下。 */
  bool x;     /**< X 键是否按下。 */
  bool c;     /**< C 键是否按下。 */
  bool v;     /**< V 键是否按下。 */
  bool b;     /**< B 键是否按下。 */
} remote_dbus_keys_t;

/** DBUS 通道归一化为 [-1, 1]；鼠标为协议报告的有符号移动量。 */
typedef struct {
  float channel[4];                                              /**< 四个模拟通道，归一化到 [-1, 1]。 */
  remote_dbus_switch_t switchPosition[REMOTE_DBUS_SWITCH_COUNT]; /**< 左右三档开关位置。 */
  int16_t mouseX;                                                /**< 鼠标 X 轴有符号移动量。 */
  int16_t mouseY;                                                /**< 鼠标 Y 轴有符号移动量。 */
  int16_t mouseZ;                                                /**< 鼠标 Z 轴有符号移动量。 */
  bool mouseLeft;                                                /**< 鼠标左键是否按下。 */
  bool mouseRight;                                               /**< 鼠标右键是否按下。 */
  remote_dbus_keys_t keyboard;                                   /**< 键盘按键状态。 */
  float wheel;                                                   /**< 拨轮数据为 0 时按中位处理 */
} remote_dbus_t;

/** DBUS 组件维护的全局数据，业务只读；访问约束同 remote_init。
 * 初始化或解析器复位后，连续收到两帧合法数据才发布在线数据。
 */
extern volatile remote_dbus_t remote_dbus;

#endif /* RMCB_REMOTE_DBUS_H_ */
