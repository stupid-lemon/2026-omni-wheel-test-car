# 架构

电机组件的配置、测量和命令使用 deg、deg/s，达妙 MIT 刚度和阻尼使用 N·m/deg、N·m·s/deg。设备协议单位换算由驱动完成。

依赖边界和开发约束见 [AGENTS](../../AGENTS.md)，模块契约直接查 [公共头](../Inc)。框架提供设备访问、算法和运行机制；业务负责目标、控制周期、模式与执行器故障策略。

## 目录与职责

| 位置 | 职责 |
|---|---|
| Inc、Src | 按职责建立同名目录，分别存放公共头、实现及私有头 |
| core | 停机、业务 OS 适配、DWT |
| math | 向量、欧拉角、四元数及无状态运算 |
| algorithm | 姿态融合、控制、规划、滤波、校验和缓冲算法，依赖 math |
| bsp | MCU 资源访问：CAN、UART、SPI、I2C、USB、GPIO、ADC、PWM、Flash |
| device | BMI088、IST8310、LED、蜂鸣器、KEY，使用 bsp 公共接口访问 MCU 资源 |
| motor、sensor、remote、control | 电机协议及发送、IMU 校准与姿态、遥控、控制器任务 |
| communication | 通用消息接口与协议虚表；computer、board、referee 按用途实现，transport.c 提供私有共用机制，组内平铺 |
| debug | 日志与 VOFA 遥测 |
| Inc/framework.h、Src/framework.c | framework_init 入口与基础初始化编排 |
| ThirdParty/RTT | SEGGER 上游包及项目 Config/SEGGER_RTT_Conf.h |
| docs、tools | 框架约定、调试配置 |
| Application/Inc、Src | 业务接口、初始化和启动编排 |
| Core、Drivers、Middlewares、USB_DEVICE、RMCB.ioc | CubeMX 管理代码与配置 |

除 Application 和 CubeMX 各行外，位置均相对 Framework。公共包含路径见 [开发规则](../../AGENTS.md)，对象库、源码登记和 Keil 接入见 [构建](../../docs/build.md)。

bsp 实现管理 MCU 外设访问、HAL 回调、同步对象及 CAN/UART 任务；device 实现板载器件行为，不直接使用 HAL、寄存器或全局 HAL 句柄。bsp 不依赖 device。基础资源初始化由 framework_init 编排，器件初始化由各自所有者负责。

## 启动

[main.c](../../Core/Src/main.c) 初始化 HAL、时钟、外设和内核，动态创建 defaultTask 后启动调度器。defaultTask 依次初始化 USB、调用 [framework_init](../Src/framework.c) 和 [robot_main](../../Application/Src/robot_main.c)。框架入口在各所属模块创建静态同步对象与 CAN/UART 任务。

默认应用仅保留 robot_main 入口，在 defaultTask 中延时等待，不启动业务线程。业务按需初始化框架服务并通过 core/os 创建独立线程。controller 每 1 ms 按登记顺序执行各实例的 pull、update、push，各阶段可选，实例请求与故障独立；串联读取上游最新有效输出。control 提供独立 PID/DJI 回调函数，update context、pull_from 和 push_to 分别绑定已有对象；算法复用 algorithm 公共接口。电机按 motor_init、登记对象的顺序接入；发送服务见 [motor/service.h](../Inc/motor/service.h)。

框架模块分为默认初始化和业务初始化：framework_init 默认初始化 DWT、GPIO、KEY、PWM、SPI、I2C、ADC、Flash、CAN、UART、USB；VOFA、motor、controller、IMU、remote、communication 等组件由业务按需初始化，当前默认应用不启动这些组件。

## 任务与内存

栈预算单位为 32 位字。defaultTask 由 CubeMX 动态创建，框架任务由所属模块 xTaskCreate 创建，业务任务由 core/os 创建。

| 任务 | 优先级 | 栈字数 |
|---|---|---:|
| defaultTask | Normal（24） | 512 |
| canRx、uartRx、imuAcquire | High（40） | 各 512 |
| controller | AboveNormal（32） | 1024 |
| motor | AboveNormal（32） | 512 |
| canTx | 33 | 512 |
| imuEstimate、remote、uartTx | BelowNormal（16） | 各 512 |
| communicationRx、communicationTx | BelowNormal（16） | 各 384 |
| idle（静态） | 0 | 128 |
| timer（静态） | 2 | 256 |

业务线程统一 Normal（24）。Realtime、Low 不分配自建线程；timer、idle 为内核任务。High 线程只采集、搬运和分发有界数据；控制与 CAN 发送高于业务，解算和普通协议处理低于业务。同级任务不保证执行顺序，业务任务须定期阻塞或延时，为低优先级处理留出运行时间。

动态任务使用 65536 B heap_4，栈和控制块分别分配，预算包含分配头、对齐及退出后尚未被 idle 回收的任务。idle/timer 栈与控制块由 CMSIS 静态提供；timer 命令队列静态分配，深度 10，不占 heap_4。DWT 使用模块内静态 1 s 周期软件定时器保活。系统节拍 1 kHz，计时与栈字为 32 位；栈余量、最低剩余堆及碎片须在目标负载下上板测量。

## 同步与缓冲

SPI、I2C、ADC、Flash 各自静态创建互斥锁，不得形成循环锁依赖。CAN 创建共享 Rx 队列及每总线 Tx 队列，UART 创建每端口 Tx 队列；SPI 初始化创建 DMA 完成的静态二值信号量，BMI088 首次初始化在注册 DRDY 前创建静态二值信号量。句柄、控制块及缓冲留在所属实现。

DRDY 和 SPI DMA 完成中断通过 xSemaphoreGiveFromISR 直接唤醒等待任务，不经过 timer 命令队列。二值信号量仅用于唤醒，满时合并通知，独立序号、时间戳和完成状态才是依据；任务有限等待后重查。SPI 每个 DMA 分块启动前清除旧令牌，完成或同步中止后再清除残留令牌。timer 保持内核配置的优先级 2，软件定时器回调须短小且不得阻塞。

| 资源 | 容量 | 元素/字节预算 |
|---|---:|---|
| CAN 共享 Rx 队列 | 32 | 24 B/项 |
| CAN1、CAN2 Tx FIFO | 各 16 | 16 B/项 |
| 每路 CAN 最新帧槽 | 8 | 独立于普通 FIFO，按 ID 独占 |
| UART1、UART2、DBUS Tx 队列 | 各 4 | 1 B 发送槽索引 |
| 每端口 UART Rx 字节环 | 512 B | 可用 511 B |
| 每端口 UART 批次描述符 | 32 | 8 B/项；每次最多交付 128 B |
| remote 批次队列 | 4 | 136 B/项，含 128 B 数据、长度和 ISR 毫秒时间 |
| IMU 原始批次 SPSC | 16 | 48 B/项，含两路三轴数据、事件时间和采集结果 |
| controller 登记表 | 16 | 实例指针；对象由业务静态持有，每实例内置一个请求槽，无请求队列 |
| motor 发送表 | 16 | DJI 命令组或 DM 对象各占一项，受两路 CAN 端点预算约束 |
| communication 链路 | 4 | 每链路 Rx 登记 60、Tx 登记 30、即时队列 4 |
| 每链路 CAN Rx | 32 帧 | 每轮最多接收 8 帧 |
| 每链路 UART Rx | 1024 B、32 描述符 | 每轮最多接收 128 B |
| 每链路发送轮次 | 即时 2、周期 2 | 即时消息数、周期回调数 |

motor 每 1 ms 遍历发送表，错过周期不补发，按组或对象短时持调度锁。DM 参数查询走普通 FIFO；总线 ID 0x7FF 为参数访问保留，禁止其他占用或并发访问。最新帧替换、取消、截止和 bus-off 行为见 [CAN](../Inc/bsp/can.h)。

canRx 等待共享 Rx 队列，每批最多分发 8 帧后延时 1 ms。canTx 独占总线启动、过滤器同步、bus-off 恢复和硬件发送；发送提交及订阅变更通知 canTx，邮箱和总线维护最多每 1 ms 重查。canTx 高于 controller/motor，提交方释放调度锁后可及时消费最新帧，避免同级控制更新反复撤销待发帧。bus-off 后清除最新待发帧，恢复阶段等待硬件 BOFF 清除，不以 HAL Start 返回代替恢复完成。通知不建立 controller、motor、canTx 的整轮顺序，实际提交受调度和总线可用性影响。

uartRx 每轮重挂接收并为每端口交付最多 128 B，轮末延时 1 ms；uartTx 独占任务侧发送启动，提交和发送完成通知唤醒，最多每 1 ms 重查。Rx 不中止发送，Tx 启动和槽状态更新使用短临界区；两线程不新增互斥锁。

imuAcquire 独占运行期 BMI088 读取、DRDY 消费、温度读取和加热控制，将原始批次发布到 SPSC 队列；imuEstimate 独占安装变换、加计低通、姿态解算和姿态快照。队满丢弃新批次并增加 sampleDropped，不覆盖消费者持有的槽；采集只写 head，解算复制后只写 tail。时间间隔或陀螺排队时间超过 100 ms 时不积分。温度由 High 线程发布，查询在短临界区内复制温度快照。

当前默认应用不登记电机或控制器，不占用 CAN 订阅、发送表项或业务任务栈。电机示例及其资源配置分别保存在 example/speed-loop 和 example/position-follow 分支。

device/key 在 GPIO 初始化后建立板载 KEY 的初始状态；由一个业务任务轮询消抖按压事件，不创建任务、队列或 EXTI 订阅。

UART DMA 与 USART Rx 中断同抢占优先级，不得嵌套写同一路 SPSC 缓冲；USB 多任务读取须串行化整个调用。批次时间、溢出和失效规则见 [UART](../Inc/bsp/uart.h)、[遥控](../Inc/remote/remote.h)。

bsp 的 CAN/UART Rx 任务仅向 communication 的 SPSC 缓冲搬运；communicationRx 解析通知，communicationTx 生成载荷并提交，两线程每轮延时 1 ms。回调及 CRC 在调度锁外；单初始化任务的登记数量及 SPSC 消费索引使用 acquire/release 发布；业务 Rx 存储更新和多生产者即时入队仍使用短时调度锁。诊断计数逐字段原子累加和读取，不要求整组同一时刻。

IMU/remote 查询任务须高于 BelowNormal，复制姿态快照或读取遥控数据期间不得阻塞。remote 查询和协议数据读取由同一业务任务串行执行，禁止 ISR；解码在锁外，同一短时调度锁内发布协议数据与在线记录。共享发布依赖 Cortex-M4 单核、对齐访问和编译器顺序；IMU 原始批次槽及索引均使用 volatile 顺序访问。volatile 不是通用屏障，移植或改变优化须重新核对。优先级不代替与 ISR、多写者或同级任务之间必要的同步，临界区不等待硬件，回调保持短小。

控制节点连接读取最新有效值，不比较轮次相等或限制轮次差，允许业务、控制和发送之间错位 1～2 轮。轮次仅供观察，不构成时效判据；有效标记、命令期限、数据超时、故障状态及外设事务保护保持独立。控制器在任务间发布参考、请求和状态，使用短时调度锁；只追加的登记表通过原子数量发布。

USB 发送先在短临界区预留静态缓冲，锁外复制数据，再于短临界区重新核对连接并提交；在途或预留时拒绝覆盖。PWM 周期参数换算在锁外完成，定时器状态核对与硬件配置共同持调度锁。电机反馈的固定协议解码和单位换算在锁外完成，累计测量、故障和启停转换仍串行处理；发送逐组保护，避免状态转换和命令提交交错。
