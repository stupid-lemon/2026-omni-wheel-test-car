# 硬件资源

目标芯片为 STM32F407。硬件配置由 [RMCB.ioc](../../RMCB.ioc) 管理。引脚、DMA 和中断变更必须同步生成代码与本表。

MCU 资源访问统一位于 bsp；device 通过 bsp 使用总线和引脚，负责板载器件行为。DWT、业务 OS 适配和停机入口归 core；HAL/RTOS 时基由 CubeMX 生成代码维护。下表中的外设访问、DMA 和 HAL 回调由对应 bsp 模块管理，配置仍由 CubeMX 生成。

复用资源前必须解除原配置和所有权。KEY 和 RGB LED 不提供设备占用接口；LED 操作及 KEY 订阅管理由调用方串行化，KEY 支持多个任务独立轮询。

## RTT 通道

RTT 经 ST-Link/SWD 读取 SRAM：上行 0 为日志，1 由 vofa 独占（2048 B 静态环）。主机连接见 [VOFA+](../../docs/vofa.md)。

## 时钟

| 资源 | 频率 |
|---|---:|
| HSE | 12 MHz |
| SYSCLK、HCLK | 168 MHz |
| APB1 | 42 MHz |
| APB1 定时器 | 84 MHz |
| APB2 | 84 MHz |
| APB2 定时器 | 168 MHz |
| USB | 48 MHz |
| ADC | 21 MHz |

PLL M、N、P、Q 分别为 6、168、2、7。DWT 使用 CPU 时钟。TIM7 用于 HAL 时基。SysTick 用于 RTOS 时基。

## 传输与输入

| 资源 | MCU 引脚 | 分配与约定 |
|---|---|---|
| SPI1 | PB3 SCK、PB4 MISO、PA7 MOSI | BMI088 总线。AF5。8 bit、mode 0、5.25 MHz。spi 使用 DMA 并同步等待完成。 |
| 加计片选 | PA4 | SPI_IMU_ACC。推挽输出。空闲高。 |
| 陀螺片选 | PB0 | SPI_IMU_GYRO。推挽输出。空闲高。 |
| I2C3 | PA8 SCL、PC9 SDA | IST8310 总线。AF4 开漏。100 kHz。器件地址为 0x0E。板载上拉为 4.7 kΩ。 |
| 丝印 UART1 | PG14 TX、PG9 RX | UART_1 对应 USART6。AF8。115200、8N1。J29 不提供电源。 |
| 丝印 UART2 | PA9 TX、PB7 RX | UART_2 对应 USART1。AF7。115200、8N1。J30 提供 5V。 |
| DBUS | PC11 RX | UART_DBUS 对应 USART3。100000、9 位字长含偶校验、2 stop。板载反相。仅接收。 |
| USART3 TX 配置脚 | PC10 | AF7。USART3 工作在 RX 模式。该脚不作为独立串口资源。 |
| CAN1 | PD0 RX、PD1 TX | AF9。1 Mbps。 |
| CAN2 | PB5 RX、PB6 TX | AF9。1 Mbps。与 CAN1 共享时钟和过滤器资源。 |
| USB FS | PA11 DM、PA12 DP | AF10。CDC。PA10 保留为 ID 配置脚。 |
| 电池电压 | PF10 | ADC_EXT 对应 ADC3_IN8。连接板载 ADC_BAT 分压。不是独立外部输入口。 |
| 内部温度 | 无外部引脚 | ADC_TEMP 对应 ADC1 内部温度通道。 |
| 内部基准 | 无外部引脚 | ADC_VREF 对应 ADC1 Vrefint。 |

ADC_BAT 使用 200 kΩ 和 22 kΩ 分压。adc 返回原始 ADC 码。物理量换算由上层负责。

ADC 读取使用 480 cycles 采样时间。SPI、I2C 和 ADC 使用各自互斥锁。UART 接收使用循环 DMA。UART 发送使用中断模式。

CAN 使用正常模式。位时序为 3 分频、1+10+3 TQ。can 使用 FIFO0。每路开放 8 条过滤订阅。CAN1 使用 bank 0–7，CAN2 使用 bank 8–15。

## GPIO 与 EXTI

| 资源 | 引脚 | 模式 |
|---|---|---|
| IST8310 reset | PG6 | 推挽输出。ist8310 驱动执行低、高复位。 |
| KEY | PA0 | 双边沿 EXTI0。板载上拉。按下为低。device/key 独占 EXTI0 订阅，按上次确认时间和状态过滤 30 ms 内的边沿并通知，轮询仅读取确认电平。 |
| BMI088 加计 DRDY | PC4 | 上升沿 EXTI4。 |
| BMI088 陀螺 DRDY | PC5 | 上升沿 EXTI9_5。 |
| IST8310 DRDY | PG3 | 上升沿 EXTI3。 |
| HW0、HW1、HW2 | PC0、PC1、PC2 | 硬件版本输入。 |

GPIO 中断脚由 gpio 分发。同编号 EXTI 不得分配给不同端口的独立输入。

## PWM

| PWM 资源 | 引脚 | 定时器通道 |
|---|---|---|
| PWM_1 | PE9 | TIM1 CH1 |
| PWM_2 | PE11 | TIM1 CH2 |
| PWM_3 | PE13 | TIM1 CH3 |
| PWM_4 | PE14 | TIM1 CH4 |
| PWM_5 | PC6 | TIM8 CH1 |
| PWM_6 | PI6 | TIM8 CH2 |
| PWM_7 | PI7 | TIM8 CH3 |
| PWM_LASER | PC8 | TIM3 CH3 |
| PWM_BUZZER | PD14 | TIM4 CH3 |
| PWM_LED_R | PH12 | TIM5 CH3 |
| PWM_LED_G | PH11 | TIM5 CH2 |
| PWM_LED_B | PH10 | TIM5 CH1 |
| PWM_HEATER | PF6 | TIM10 CH1 |

七路外部 PWM 使用前必须设置周期。板载固定用途的默认频率如下。

| 用途 | 频率 |
|---|---:|
| 激光 | 20 kHz |
| 蜂鸣器 | 4 kHz |
| RGB LED | 约 1.282 kHz |
| IMU 加热 | 20 kHz |

同一定时器的通道共享周期。修改周期前必须停止该定时器的全部输出通道。初始化和停机要求见 [输出规则](output_policy.md)。

## DMA

DMA 均为字节对齐、外设地址固定、内存递增、FIFO 关闭。

| 请求 | Stream | Channel | 模式 | 仲裁优先级 |
|---|---|---:|---|---|
| SPI1_RX | DMA2_Stream0 | 3 | NORMAL | VERY_HIGH |
| SPI1_TX | DMA2_Stream3 | 3 | NORMAL | HIGH |
| USART1_RX | DMA2_Stream2 | 4 | CIRCULAR | VERY_HIGH |
| USART1_TX | DMA2_Stream7 | 4 | NORMAL | HIGH |
| USART3_RX | DMA1_Stream1 | 4 | CIRCULAR | VERY_HIGH |
| USART6_RX | DMA2_Stream1 | 5 | CIRCULAR | VERY_HIGH |
| USART6_TX | DMA2_Stream6 | 5 | NORMAL | HIGH |

SPI1 DMA 由 spi 独占。DMA 使用普通 SRAM 暂存区。UART TX 的 DMA 配置作为保留资源，uart 不使用这些 UART DMA 发送。回收前必须同步移除 HAL 挂接、IRQ 和 .ioc 配置。

## IRQ

NVIC 使用 PRIORITYGROUP_4。数值越小，紧急度越高。

| IRQ | 抢占优先级 | 子优先级 |
|---|---:|---:|
| EXTI0、EXTI3、EXTI4、EXTI9_5 | 5 | 0 |
| 上表七路 DMA Stream | 5 | 0 |
| USART1、USART3、USART6 | 5 | 0 |
| CAN1_RX0、CAN2_RX0 | 5 | 0 |
| CAN1_SCE、CAN2_SCE | 5 | 0 |
| OTG_FS | 5 | 0 |
| TIM7 | 15 | 0 |
| SysTick、PendSV | 15 | 0 |

CAN 错误通知使用 SCE 中断。CAN 发送通过任务轮询邮箱处理，不使用 TX 完成中断。

调用 FreeRTOS ISR API 的中断优先级数值必须不小于 5。DMA 仲裁优先级与 NVIC 抢占优先级独立配置。

## 预留接口

| 接口 | 引脚 | 配置与约束 |
|---|---|---|
| 外部 SPI2 | PB12 CS、PB13 SCK、PB14 MISO、PB15 MOSI | U17 接口。CS 为输出，其余为 AF5。使用前按外设要求配置控制器与片选。 |
| 外部 I2C2 | PF1 SCL、PF0 SDA | U17 接口。AF4 开漏。使用前配置控制器。 |
| 摄像头 I2C1 | PB8 SCL、PB9 SDA | J33 接口。AF4 开漏。使用前配置控制器。 |
| DCMI 同步 | PA6 PCLK、PH8 HSYNC、PI5 VSYNC | J33 接口。AF13。 |
| DCMI 数据 | PH9、PC7、PE0、PE1、PE4、PI4、PE5、PE6 | 依次为 D0–D7。AF13。 |
| SWD | PA13、PA14 | 调试专用。 |
| HSE | PH0、PH1 | 晶振专用。 |

未列出的引脚不自动视为空闲。分配前必须核对封装、板载连线、电源和启动用途。

物理连接以本地原理图和用户手册为依据。软件配置不能替代外接设备的电气核对。

## 键值 Flash

Sector 10/11 分别从 0x080C0000/0x080E0000 起，各 128 KiB，由 flash 独占。应用链接区为前 768 KiB。普通 ELF 烧录只擦写镜像涉及的扇区，保留存储区。全片擦除会清除保存值。

键 1 分配给 IMU 校准。存储与失败契约见 [bsp/flash.h](../Inc/bsp/flash.h)，校准负载见 [sensor/imu.c](../Src/sensor/imu.c)。
