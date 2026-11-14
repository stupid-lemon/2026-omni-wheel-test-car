# KEY 按键示例

robot_main 在 framework_init 完成后通过 core/os 创建 keyExample 常驻 Normal 线程，栈预算为 256 个 32 位字。示例读取板载 KEY 并控制 RGB LED，与电机示例独立运行。

线程入口关闭 LED，每 10 ms 调用 key_get 读取当前消抖状态，并由业务判断 KEY_STATE_UNPASSED 到 KEY_STATE_PASSED 的按下沿。与上次确认状态不同且间隔至少 30 ms 的边沿立即确认，每次有效按下切换绿色 LED，亮度为 10%；长按只切换一次，松开后可再次触发。示例以首次轮询电平作为基准；启动时已按住不会切换 LED，须先松开再按下。

每次按压切换业务开关状态并调用 LED 接口；点亮和关闭均无返回值，业务状态不表示硬件执行成功。轮询间发生的短脉冲可能漏检。不重复初始化 KEY，业务不注册 EXTI 回调，不操作电机。

源码见 [key_example.c](../Application/Src/key_example.c)，接口契约见 [device/key.h](../Framework/Inc/device/key.h)。

LED 操作由调用方保证串行，KEY 可由多个任务独立轮询。KEY 消抖由 EXTI 中断独立推进，无内部线程。

KEY 还支持 key_subscribe(callback, context) 和 key_unsubscribe()。回调接收高低电平，仅在消抖电平变化时通知；轮询不消费通知。回调在 EXTI ISR 中执行，不依赖轮询；只允许有界数据搬运、计数或 ISR-safe 操作，不能阻塞、打印或调用 KEY 任务接口，完整约束见公共头。业务自行解释按下、松开和长按。
