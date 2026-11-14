# 单 DJI 电机固定电流示例

入口为 Application/Src/robot_main.c，实现在 Application/Src/motor_example.c。robot_main 初始化 motor 后创建 motorExample 常驻 normal 线程，栈预算为 512 个 32 位字。

电机为 CAN1 上 ID 1 的 C620/M3508，减速比 19，方向 +1。线程入口创建电机，每轮读取运动反馈，仅在反馈有效时提交固定 0.5 A 电流，然后延时 1 ms，不使用 PID。电流在 MOTOR_EXAMPLE_CURRENT_A 配置；固定电流不限制转速，操作前须固定电机并确认机械允许持续转动。

每轮通过 motor_dji_getMeasure 保存 measure：position 为输出轴位置（deg），velocity 为速度（deg/s），totalPosition 为累计位移（deg）。读取失败时保留上次快照并调用 stop 清零目标，初始快照为零。接收时间 receivedAtMs（ms）及原始 angle、speed 和 totalAngle 保存在 feedback 中，不随 getMeasure 返回。totalAngle 为原始编码器累计刻度，8192 刻度/转子圈，reset 成功后清零；不应用方向或减速比。反馈存储在全局数组 motor_dji_feedback[bus][反馈 ID - 0x200]；本例对应 motor_dji_feedback[CAN_1][1]。运动测量独立存储在 motor.measure，与反馈数组无嵌套或指针关联；totalPosition 使用 float。三个测量值分别由原始 angle、speed、totalAngle 结合方向、减速比和软件零位换算，totalPosition 不独立累加。电流和温度保存在该项的 current（协议原始电流整数，非 A）和 temperature（°C），仅供调试器只读观察，不随 getMeasure 返回；离线时单帧数据仍随合法反馈更新，totalAngle 和 totalPosition 冻结。直接调试观察不保证跨字段一致。

示例不调用 motor_dji_reset，不自动恢复驱动。setCurrent 无返回值，离线或超限时忽略设置且不续期。登记后驱动等待首帧有效反馈自动完成首次 reset；此前运动反馈读取失败、measure 保持初始零值。成功提交后由驱动续期 20 ms；命令到期清零并锁定离线，反馈重连不自动恢复输出。

软件停机依赖处理器、调度、CAN 和电调正常工作；已进入硬件邮箱的帧不能撤回。零电流不表示机械静止。上板须核对方向、电流、命令超时与断线行为，并测量栈和 heap 最低余量。
