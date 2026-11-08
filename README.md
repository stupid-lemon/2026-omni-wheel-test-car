# RMCB

RMCB 是 RoboMaster C 型开发板的固件框架，使用 STM32F407、CubeMX 和 FreeRTOS。机器人业务放在 `Application/`。当前分支仅保留 `robot_main` 入口，默认延时等待，不启动业务线程。

电机示例分别保存在 `example/speed-loop`（单 M3508 速度闭环）和 `example/position-follow`（CAN1 ID 2 输入、ID 1 转子位置跟随）分支。切换对应分支后，配置与操作见 `docs/motor_example.md`。

## 文档

| 文档 | 内容 |
|---|---|
| [开发规则](AGENTS.md) | 分层、命名、并发和错误策略 |
| [C 实现文件编写规范](Framework/docs/c_style.md) | 头文件分段、函数划分、控制流、单位和代码段注释 |
| [待办](Framework/todo.md) | 未完成的开发、接入和验证事项 |
| [架构](Framework/docs/architecture.md) | 目录职责、启动路径和资源预算 |
| [Controller 统一设计](docs/controller_design.md) | pull/update/push 组合、独立实例、内部调度与架构图 |
| [硬件资源](Framework/docs/hardware_resources.md) | 引脚、外设、DMA 和 IRQ 分配 |
| [VOFA+ 遥测](docs/vofa.md) | 上位机连接与排障 |
| [输出规则](Framework/docs/output_policy.md) | 启动输出和停机边界 |
| [构建与调试](docs/build.md) | 工具链、命令、调试和验证约定 |

## 外部资料

[RMCB.ioc](RMCB.ioc) 保存本工程的 CubeMX 配置。

| 资料 | 本地版本与用途 |
|---|---|
| [C 型板用户手册](<docs/RoboMaster  开发板 C 型用户手册.pdf>) | v1.0，接口线序和板载功能 |
| [C 型板原理图](<docs/RoBoMaster 开发板 C 型原理图.pdf>) | V1.0，板级连线 |
| [BMI088 数据手册](docs/bst-bmi088-ds001.pdf) | Revision 1.9，寄存器、通信时序和规格 |
| [RoboMaster 通信协议](<docs/RoboMaster 2027 机甲大师高校系列赛通信协议 V1.0.0（20261029）.pdf>) | 2027 赛季 V1.0.0，裁判系统通信协议。 |
