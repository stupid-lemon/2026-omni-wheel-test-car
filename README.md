# RM2027CB-OMNI

四轮十字全向底盘的最小工程（RoboMaster C 型板 / STM32F407IGHx）。
只保留“遥控 -> 运动学 -> 四轮转速闭环 -> 电流”这一条链路，其余框架模块已移除。

## 目录

| 路径 | 作用 |
|---|---|
| `Application/Src/chassis.c` | **运动学与四轮闭环，实车参数都集中在文件开头** |
| `Application/Src/robot_main.c` | 遥控映射、使能逻辑、状态灯、VOFA 遥测 |
| `Framework/` | 只保留 core、bsp(can/uart/pwm/gpio/usb)、led、dji 电机、sbus、pid |
| `Core/` `Drivers/` `Middlewares/` `USB_DEVICE/` | CubeMX 生成代码，保持原样 |

## 轮子布局

```
            A 正前 (ID 1)
                 │
   D 正左(3) ────┼──── B 正右 (ID 4)
                 │
            C 正后 (ID 2)
```

编号顺时针 A→B→C→D，对应的 C620 ID 是 **A=1、B=4、C=2、D=3**。
实测相对的两台是 **ID1/ID2** 和 **ID3/ID4**：前者装在正前/正后（管前后），后者装在正右/正左（管平移）。十字布局的轮子分工是固定的：

| 指令 | 参与轮子 |
|---|---|
| vx 前后 | 只有 A、C（一正一反） |
| vy 左右 | 只有 B、D（一正一反） |
| wz 自转 | 四个轮子同向 |

解算：

```
A = ( vx + l·wz) · K      C = (-vx + l·wz) · K
B = ( vy + w·wz) · K      D = (-vy + w·wz) · K
K = 57.2958 / 轮半径(m)      单位：m/s -> deg/s
```

## 控制链

```
CH2 前后 / CH1 左右 / CH4 转向
        │ 死区 + 满量程映射
        ▼
   车体速度 (vx, vy, wz) ──► 加速度斜坡 ──► 逆解 ──► 等比限幅
                                                        │
       四轮转速 PID（deg/s -> A）◄── 编码器实测 ◄────────┘
                     │
                     ▼
              motor_dji_setCurrent
```

## 要改的参数

全部在 `Application/Src/chassis.c` 顶部：

```c
CHASSIS_WHEEL_RADIUS_MM    75     // 轮子有效半径，mm
CHASSIS_HALF_WHEELBASE_MM  210    // 半轴距 l，mm
CHASSIS_HALF_TRACK_MM      210    // 半轮距 w，mm
CHASSIS_MAX_WHEEL_DEG_S    2000   // 单轮转速保护上限
CHASSIS_CURRENT_LIMIT_A    3.0f   // 单轮电流上限，第一次验证方向先改 1.0f
CHASSIS_LINEAR_ACCEL_MPS2  3.0f   // 线加速度上限，打滑就降到 2.0
```

以及 `s_motorConfig` 里四个 `direction`（现在按镜像安装猜的是 `+1, -1, -1, +1`），
**必须架空实测**：填反是正反馈，飞车。

摇杆通道在 `robot_main.c` 的 `chassis_task` 里（`channel1` / `channel2` / `channel4`），
方向反了改 `APP_SIGN_*`。

## 编译与下载

Keil：打开 `MDK-ARM/RMCB.uvprojx`，`F7` 编译，`F8` 下载（调试器已是 ST-Link）。
命令行：`UV4 -r RMCB.uvprojx -j0 -o keil-build.txt`。

CMake：`cmake --preset Debug && cmake --build --preset Debug`。

## 状态灯（板载 RGB）

| 颜色 | 含义 |
|---|---|
| 蓝 | 遥控离线（SBUS 没通，或接收机处于 failsafe） |
| 黄 | 遥控在线，等摇杆回中才使能 |
| 红 | 已使能，但四轮反馈不全 |
| 绿 | 正常，可以跑 |

上电初始化时如果某台电调没有反馈，灯会按 **A 红 / B 绿 / C 蓝 / D 白** 闪烁，
闪烁的那一色就是正在等的那台电机。

## 遥测（VOFA+）

USB CDC 虚拟串口，JustFloat 16 通道，50 Hz：

| 通道 | 内容 |
|---|---|
| 1–3 | CH1 / CH2 / CH4 摇杆 |
| 4–7 | A B C D 目标转速 deg/s |
| 8–11 | A B C D 实测转速 deg/s |
| 12–15 | A B C D 电流 A |
| 16 | 四轮反馈是否齐全 |

## 已移除的模块

IMU（BMI088/IST8310/温控/校准）、裁判系统与上位机通信、VT03 图传、DM 电机、
按键/蜂鸣器、ADC/I2C/SPI/Flash 的设备封装、controller 控制器框架、daemon 呼吸灯示例。
CubeMX 生成的外设初始化（ADC/I2C/SPI 等）保持原样：只是初始化，不参与控制。
