# PID 一阶对象示例

入口为 Application/Src/robot_main.c，实现在 Application/Src/pid_example.c。pidExample 是独立的常驻 normal 线程，栈预算为 256 个 32 位字，不访问电机。

线程创建 PID，以 ±1 方波为目标控制无量纲模拟对象：dy/dt = (u - y) / tau，tau = 0.1 秒，初始测量值为 0。目标相位以系统启动时间为基准，每 1000 ms 翻转一次，周期为 2 秒，占空比为 50%；切换时保留 PID 历史。每轮先更新目标并调用 pid_step，再用前向欧拉法更新对象，最后延时 1 ms。计算 dt 固定为 0.001 秒，不代表实际任务调度间隔。

PID 参数为 P = 1、I = 5、D = 0，输出和积分贡献均限幅到 ±2。参数集中在 pidConfig，目标和模型常量在文件顶部。调试器可观察全局变量 target、measurement、output 和 pid；将 target 与 measurement 加入 Keil Logic Analyzer，可观察方波目标与跟踪曲线。

电机固定电流示例见 [motor_example.md](motor_example.md)。两个示例各自持有状态，不交换控制数据。
