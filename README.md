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

底盘支持两种布局，在 `Application/Src/chassis.c` 顶部用 `CHASSIS_LAYOUT_X` 切换：

| 宏 | 布局 | 特点 |
|---|---|---|
| `0` | 十字型 | 轮子在正前/正后/正左/正右，平移只用一对轮子 |
| `1` | **X 型（当前）** | 轮子在四个角，解算坐标系旋转 45°，平移时四个轮子都参与 |

当前是 **X 型**，俯视：

```
      A ╲        ╱ B
         ╲      ╱
         ╱      ╲
      D ╱        ╲ C
```

编号顺时针 A→B→C→D，对应的 C620 ID 是 **A=1、B=4、C=2、D=3**（ID 与物理位置不是按顺序装的）。

X 型解算 = 先把**前进后退和左右平移两轴对调**，再做 45° 旋转（旋转沿用十字型原来的加减顺序）：

```
axisX = vy ,  axisY = vx
vx' = ( axisX + axisY) · 0.7071
vy' = (-axisX + axisY) · 0.7071

A = ( vx' + l·wz) · K      C = (-vx' + l·wz) · K
B = ( vy' + w·wz) · K      D = (-vy' + w·wz) · K
K = 57.2958 / 轮半径(m)        单位：m/s -> deg/s
```

展开后：

```
A = ( vx + vy)/√2 + r·wz      B = ( vx - vy)/√2 + r·wz
C = (-vx - vy)/√2 + r·wz      D = (-vx + vy)/√2 + r·wz
```

前进时对角两轮同向、相邻两轮反向，四个轮子都参与。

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

几何与限制在 `Application/Src/chassis.c` 顶部，摇杆量程在 `robot_main.c`：

```c
/* chassis.c */
CHASSIS_WHEEL_RADIUS_MM    75       // 轮子有效半径，mm
CHASSIS_HALF_WHEELBASE_MM  210      // X 型：轮心到车体中心的距离（l = w）
CHASSIS_HALF_TRACK_MM      210
CHASSIS_MAX_WHEEL_DEG_S    4000     // 单轮转速上限（14:1 电机的物理上限）
CHASSIS_CURRENT_LIMIT_A    10.0f    // 单轮电流上限
CHASSIS_LINEAR_ACCEL_MPS2  30.0f    // 线加速度上限（放开，靠电流兜底）
CHASSIS_INTEGRAL_LIMIT_A   2.0f     // 积分限幅，防大步阶超调
CHASSIS_BRAKE_ENTER_DEG_S  80.0f    // 高于此转速才主动制动
CHASSIS_BRAKE_EXIT_DEG_S   40.0f    // 低于此转速断开，靠摩擦停

/* robot_main.c */
APP_MAX_LINEAR_MPS         4.0f     // 满舵 4 m/s
APP_MAX_ANGULAR_RPS        22.0f    // 满舵 22 rad/s（约 3530 deg/s 轮速）
```

四台电调的减速比按实车配置在 `s_motorConfig` 里（当前四轮都是 **14:1**），
四轮 PID 增益在 `s_pidGains` 里，**目前四轮相同**；只有在某一台确实跟踪异常时才单独改那一行。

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
