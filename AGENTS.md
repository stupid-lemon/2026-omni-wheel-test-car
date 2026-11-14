# AGENTS.md - RMCB

项目使用 RoboMaster C 型开发板、STM32F407、CubeMX 和 FreeRTOS。
指令优先级：用户/系统指令 > 本文件 > 代码现状 > 个人偏好。

Core、Drivers、Middlewares、USB_DEVICE 和 .ioc 由 CubeMX 管理，本文件不约束其生成行为。生成配置与自写代码冲突时须同步修正，并在提交说明中记录。

## 1. 分层与接口

| 层 | 可以依赖 | 禁止 |
|---|---|---|
| Framework/core | C 标准库、HAL/CMSIS、FreeRTOS、同组接口 | math、algorithm、bsp、device、debug、设备服务、Application |
| Framework/math | C 标准库、实现文件中的 core/panic.h | algorithm、HAL、FreeRTOS、其他板级接口、设备服务、Application、全局状态 |
| Framework/algorithm | C 标准库、math 公共接口、实现文件中的 core/panic.h | HAL、FreeRTOS、其他板级接口、设备服务、Application、全局状态 |
| Framework/bsp | C 标准库、HAL、FreeRTOS、math、algorithm、core 公共接口、同组公共接口 | device、设备与框架服务、debug、Application |
| Framework/device | C 标准库、FreeRTOS、math、algorithm、core、bsp、同组公共接口 | 直接 HAL、寄存器、全局 HAL 句柄、设备与框架服务、Application、其他模块的内部静态量 |
| Framework/Src/framework.c | core、bsp、device 初始化挂接 | 设备与框架服务、Application |
| Framework/debug | C 标准库、FreeRTOS、core、bsp、device 和同组公共接口、SEGGER RTT（仅 log 和 vofa） | 直接 HAL、寄存器、全局 HAL 句柄、设备服务、Application |
| Framework 的设备与控制服务 | C 标准库、FreeRTOS、math、algorithm、core、bsp、device 公共接口、debug、明确声明的同级公共接口 | Application、直接 HAL、MCU 寄存器、全局 HAL 句柄、SEGGER RTT |
| Application | core/os 和 core/dwt、algorithm、bsp、device、设备与框架服务公共接口 | 直接 HAL、寄存器、全局 HAL 句柄、框架私有接口 |

依赖保持单向；修改边界前先修改本表，并在提交说明中记录理由。目录、职责和资源归属见 [架构](Framework/docs/architecture.md)，构建配置须与规则一致。

Application 编排初始化和启动。框架任务直接使用 FreeRTOS 原生接口，由所属模块管理生命周期；业务通过 core/os 创建常驻任务，创建时通过 os_priority_t 选择优先级，不提供句柄、退出或删除接口。core/os 只提供任务创建、毫秒时间、延时和调度锁，不提供静态创建或同步对象接口。

每个业务拥有独立线程；robot_main 编排按需框架模块初始化并通过 core/os 创建业务线程，业务自身初始化在线程入口完成，不集中轮询各业务。

除 math、algorithm 外，Framework 实现可用 FreeRTOS；公共头不暴露 RTOS 类型。core/os 公共头不含 HAL/RTOS 头，适配留在 os.c；Application 不直接依赖 FreeRTOS 或 cmsis_os2.h。math、algorithm 仅在实现文件包含 core/panic.h，不使用 core 任务、DWT 或其他板级接口。

公共头只暴露上层接口、统计和约定的只读调试数据，不暴露 HAL 句柄、生成挂接回调或内部量。framework.h 公开 framework_init；core、bsp、device 的内部初始化声明留在调用方 .c。默认初始化由 framework.c 编排，业务按需的框架模块初始化由 robot_main 编排，BMI088/IST8310 由 sensor/imu 初始化。生成文件在 USER CODE 段包含公共头、调用框架入口；USB 等挂接函数在调用方 USER CODE 段声明，在所属模块实现。

组件默认单实例、调用方串行访问；电机和 controller 采用调用方持有的多实例对象。专项规范、[公共头](Framework/Inc)契约和实现中的内部约束均须遵守；电机设计与私有调度见 [runtime.h](Framework/Src/motor/runtime.h)，日志记录见 [log.c](Framework/Src/debug/log.c)。

CubeMX 只创建 defaultTask 并启动调度器。框架模块创建自身 RTOS 对象，句柄和静态存储留在所属实现；CAN/UART 处理任务归 bsp。启用 DMA 接收、CAN 通知或注册 ISR 回调前，先创建该路径所需的 RTOS 对象。

## 2. 配置与命名

Framework 保留 Inc/Src 同名职责目录，各模块内部平铺；公共头放 Inc，实现及私有头放 Src，framework.h/c 为默认初始化根入口。Application 当前单模块平铺，生成代码和第三方保持原结构。公共 include 以 Framework/Inc 为根且包含完整分组路径，构建不递归开放分组目录。移动文件时同步 CMake、Keil 和文档路径。

| 对象 | 命名 |
|---|---|
| 文件 | snake_case，省去路径已表达的分类前缀；MCU 资源文件为 bsp 下的 module.c/h，板载设备文件为 device 下的 module.c/h |
| 公共接口、全局符号 | 模块名前缀，不加层名前缀；板级接口为 module_lowerCamel，保留 Rx/Tx/Irq/Isr；core/os 使用 os_ |
| 入口 | framework_init、panic |
| 类型 | module_t、module_stats_t |
| 常量、头保护宏 | `模块_` 前缀、`RMCB_模块_H_` |
| 内部符号 | static、lowerCamel，不进入公共头 |
| RTOS 存储 | 对象名_cb、对象名_buffer |
| bsp 通信统计 | volatile 全局单例 module_stats[] |

实现写法遵守 [C 风格](Framework/docs/c_style.md)，排版使用 .clang-format。沿用工程 C 标准，不另设严格 C99 检查。
栈预算以 32 位字计数；队列深度与元素类型在所属模块定义，缓冲大小由 sizeof 推导。对象归属或队列预算变化须同步资源文档。

## 3. 并发与内存

公共接口默认在 RTOS 任务上下文调用，调用方保证上下文及调度状态；接口不重复检查 ISR、调度器启动或调度锁状态，嵌套调度锁所需的状态读取除外。ISR 接口带 _fromIsr 或明确标注 ISR-safe，由调用方保证 ISR 上下文；回调上下文写入公共头。

ISR 只搬数据和计数，不阻塞、打印、延时、分配内存或持有长临界区。队列和缓冲有界，深度为编译期常量；满时按契约丢弃、计数并返回失败，ISR 不等待空位。

RingBuffer 使用 SPSC：生产者只写 head/dropped，消费者只写 tail，多生产者或消费者须外部串行化。仅无法用 SPSC 表达的共享状态使用 FreeRTOS 临界区，持有时间以微秒计，正常返回路径配对退出。

框架内部任务可用 xTaskCreate 从 heap_4 动态分配，所属模块处理创建失败；core/os 创建业务任务失败直接 panic，不返回创建结果。自写模块不直接用 malloc、free 或 pvPortMalloc。互斥锁、信号量、队列和事件标志由所属模块原生静态创建，不占 heap_4。

## 4. 返回值与错误

组件测量读取以返回值表示整体有效性，失败保留输出；不同生命周期或型号的测量用独立接口，不叠加逐字段有效位。诊断状态与业务数据分离，bsp 原始缓冲失败语义由接口约定。

| 接口 | 返回值 |
|---|---|
| 无可恢复失败的设置、登记、延时 | void |
| 状态查询、开关 | bool |
| 入队、提交 | int：0 成功，-1 可恢复失败 |
| 批量收发 | size_t：实际字节数，0 无数据 |

bsp/device 可恢复错误返回失败并计数，不打印，正常空读不计错；ADC/PWM 不设统计，BMI088/IST8310 沿用 SPI/I2C 统计。CAN、UART、SPI、I2C、USB 保留成功与错误统计，新增统计遵循同名同形规则。

非法参数、重复独占订阅、预算耗尽、静态对象缺失和状态损坏属于契约违例。core、bsp、device、math、algorithm 在出错位置调用 panic，不另写停机循环或包装；其他不可恢复错误最终进入同一入口。初始化检查原生 RTOS 对象创建结果，失败 panic；运行接口不重复检查句柄。BMI088/IST8310 初始化失败 panic。Error_Handler 仅供 CubeMX/HAL 生成代码。

core/panic.h 的 panic 宏自动传入行号、文件和函数，panic_ 在 core/panic.c 中只关闭中断并永久循环，不打印、保存参数或清理外设；调用前无需退出临界区。日志契约见 [log.h](Framework/Inc/debug/log.h)，输出边界见 [输出规则](Framework/docs/output_policy.md)，RTT 集成见 [构建](docs/build.md)。

## 5. 文档与验证

代码能直接表达的信息不重复注释。公共头维护调用契约，补充单位、协议、上下文、生命周期、并发和失败语义；实现文件维护内部格式、约束和调试符号。共同契约集中声明，各接口只补充差异；保留 Doxygen 所需说明。

约定文档用简单陈述句记录职责、行为、接口和长期约束，不写设计推导、进度、构建占用快照、局部变量、临时验证或提交流水。Framework/docs 维护跨模块约定和资源分配，docs 维护工程操作和外部资料，避免与模块说明重复。

Framework/todo.md 只保留未完成事项，完成后删除，不保留完成标记或历史。变更、验证方式、范围及实现提交写入 Git 提交说明，代码、规则与契约保持一致。未经上板只能声明构建通过；上板结论限定具体镜像和测试范围。

README.md 为入口；架构、硬件、输出和 C 风格分别维护，组件契约直接查公共头，调试与验证归入构建说明。
