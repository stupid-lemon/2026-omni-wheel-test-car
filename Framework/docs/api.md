# RMCB API

RMCB 是面向 RoboMaster C 型开发板的 STM32F407 固件框架，使用 CubeMX 和 FreeRTOS。
本帮助文档提供框架公共接口、类型和调用契约。

## 接口导航

可通过 [文件列表](files.html) 浏览头文件，通过 [数据结构](annotated.html) 查找类型。
各头文件说明接口的单位、上下文、生命周期、并发要求和失败语义。

| 模块 | 职责与公共接口 |
|---|---|
| 初始化 | @ref framework.h |
| core | 业务任务与时间：@ref os.h 、@ref dwt.h ；契约违例停机：@ref panic.h |
| math | @ref vector.h 、@ref euler.h 、@ref quaternion.h |
| algorithm | 控制与规划：@ref pid.h 、@ref planner.h ；姿态与滤波：@ref attitude.h 、@ref smoother.h ；数据处理：@ref crc.h 、@ref ringbuffer.h |
| bsp | 通信：@ref can.h 、@ref uart.h 、@ref spi.h 、@ref i2c.h 、@ref usb.h ；其他资源：@ref gpio.h 、@ref adc.h 、@ref pwm.h 、@ref flash.h |
| device | 板载设备：@ref led.h 、@ref buzzer.h 、@ref key.h ；传感器：@ref bmi088.h 、@ref ist8310.h |
| motor | 发送服务：@ref service.h ；电机协议：@ref dji.h 、@ref dm.h |
| sensor | IMU 校准与姿态：@ref imu.h |
| remote | 遥控服务：@ref remote.h ；协议：@ref dbus.h 、@ref sbus.h 、@ref vt03.h |
| control | 周期控制节点：@ref controller.h ；适配器：@ref pid_adapter.h 、@ref dji_adapter.h |
| communication | 通用消息：@ref communication.h ；协议：@ref computer.h 、@ref board.h 、@ref referee.h 、@ref referee_types.h |
| debug | 日志：@ref log.h ；遥测：@ref vofa.h |

## 接入顺序

1. 由 `robot_main` 按需初始化电机、IMU、遥控、控制和通信等框架服务。
2. 通过 @ref os.h 创建业务线程，各业务在线程入口完成自身初始化。

公共接口默认在 RTOS 任务上下文调用；ISR 接口与回调上下文以所属头文件的声明为准。
电机和控制器使用调用方持有的多实例对象，其他组件默认单实例、由调用方串行访问。
