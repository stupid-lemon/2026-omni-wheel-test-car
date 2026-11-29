# 四轮全向底盘 · 轮系建模与调车

基于同事的 RM2027CB-OMNI 工程（RoboMaster C 型板 / STM32F407IGHx）做的**轮系阻力辨识、
前馈补偿、功率标定**工作。目标只有三条：

1. **台架上的轮系阻力模型**：克服阻力所需的力矩电流 = f(转速)
2. **平移与旋转工况的功率曲线**：自转 30/60/90/120 rpm，直线 1→3 m/s
3. **能稳定平移旋转**，加减速响应灵敏、四轮同步

原始工程只保留「遥控 → 运动学 → 四轮转速闭环 → 电流」一条链路，其余框架已裁掉。
原始说明（轮子布局、C620 ID 映射、解算公式）见 [`docs/原工程说明-README.md`](docs/原工程说明-README.md)。

---

## 结论速览

| 项目 | 结果 | 详情 |
|---|---|---|
| 轮系摩擦 | 非线性：`i_c + βω` 只解释 63–85%，`a + b√ω` 解释 81–96% → 前馈改用 **18 点实测分段表** | [实测结果](docs/轮系阻力模型辨识-实测结果.md) |
| 转动惯量 J | **4.73–4.96e-4 A/(deg/s²)**，四轮差 5% 内；三种方法（阶跃/滑行/回归）交叉验证 | 同上 |
| 前馈效果 | 起步 10–90% 上升 **250–316 ms → 28–36 ms**（快 7 倍），四轮极差 **62 ms → 4 ms** | [工作总结](docs/工作总结-2026-11-29.md) |
| 自旋功率 | `P = 0.378·rpm − 2.35 W`，**R² = 0.9998** | [功率标定](docs/功率标定-方法与结果.md) |
| 直线功率 | 未测（需要 ≥20 m 直线场地） | 同上 |
| 落地手感 | 直行仍有轻微右偏（未标定）；转向已降满舵角速度 + 三次曲线 | [工作总结](docs/工作总结-2026-11-29.md) |

---

## 目录

| 路径 | 作用 |
|---|---|
| `Application/Src/chassis.c` | **运动学 + 四轮闭环 + 前馈补偿**，实车参数集中在文件开头 |
| `Application/Src/robot_main.c` | 遥控映射、使能逻辑、状态灯、遥测 |
| `Application/Src/chassis_ident.c` | **（bench 分支）** 辨识/标定固件：ASCII 命令、500 Hz 遥测、单轮点动 |
| `Framework/` | 精简框架：core、bsp(can/uart/pwm/gpio/usb)、led、dji 电机、sbus、pid |
| `Core/` `Drivers/` `Middlewares/` `USB_DEVICE/` | CubeMX 生成，保持原样 |
| `tools/id_bench/` | **上位机工具链**：辨识、功率扫描、录像抽帧、分析出图 |
| `docs/` | 方案、实测结果、功率标定、工作总结 |
| `release/` | 成品固件 hex 与相对原版的源码 diff |

### 分支

| 分支 | 内容 |
|---|---|
| `main` | **生产固件**：前馈 + 转向手感 + 偏航/制动补偿，只有遥控一条路径 |
| `bench-ident` | 生产固件 + 辨识/标定能力（`chassis_ident.c`、500 Hz 遥测、`ARM/W/I/V/Z/O` 命令） |

平时跑车用 `main`；要重新做辨识或功率标定，切到 `bench-ident` 烧录，测完再烧回来。

---

## 编译与烧录

本机工具链（非标准位置，容易踩坑）：

```
Keil MDK    : D:\Keil_v5\UV4\UV4.exe          (C:\Keil_v5 只有 C51/C251，编不了)
STM32 CLI   : D:\STM32CTL\STM32CubeCLT_1.22.0\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe
```

```powershell
# 编译（-b 增量，-r 全量重建）
Start-Process -FilePath 'D:\Keil_v5\UV4\UV4.exe' `
  -ArgumentList '-b','MDK-ARM\RMCB.uvprojx','-j0','-o','build.log' -Wait -PassThru

# 烧录
STM32_Programmer_CLI.exe -c port=SWD freq=1000 -w MDK-ARM\RMCB\RMCB.hex -v -rst
```

正常构建（`main` 分支）：`Code=70884 RO-data=3124 RW-data=5536 ZI-data=92972`。

---

## 上位机工具链

Python 3.9 @ `D:\Python\Python39`，依赖 `pyserial`、`numpy`、`matplotlib`、`opencv-python`。
所有脚本都在 `tools/id_bench/`，板子 USB（CDC）插上后是 `COM3`。

| 脚本 | 用途 |
|---|---|
| `host_logger.py` | 跑辨识场景（`smoke/t1/t2/t3/t4/v/all`）并存 npz |
| `power_sweep.py` | 功率扫描：`--kind spin|line|wheel`，`--auto` 配合录像 |
| `meter_fill.py` | 把功率表读数（人看/抽帧）填进 CSV |
| `plot_power.py` | 功率曲线 + 线性拟合 + R² |
| `video_frames.py` | 从录像按时间抽帧 |
| `identify.py` | 单轮点动，用来确认 `A/B/C/D` 分别对应哪个物理轮 |
| `record_drive.py` | 被动录一段遥控操作（不发命令，人推杆） |
| `drive_report.py` | 实录分析：上升时间、峰值电流、稳态偏差、出图 |
| `selftest.py` | 假数据自检：已知真值反演，验证分析链路 |

### 辨识固件命令（`bench-ident` 分支）

| 命令 | 含义 |
|---|---|
| `ARM` / `DIS` | 接管 / 交还遥控（需四轮反馈齐全） |
| `W a b c d` | 四轮转速闭环（deg/s），走生产 PID |
| `I a b c d` | 四轮开环电流（A） |
| `V vx vy wz` | 车体速度阶跃，走完整生产链路（斜坡+限幅+前馈） |
| `Z` | 断流滑行 |
| `O n v` | 单轮点动（n=1..4 → A..D，±600 deg/s 限幅 3 A） |

安全线：250 ms 无有效命令自动断流；遥控在线时摇杆偏离 >0.30 立即解除接管。

---

## 关键参数（`Application/Src/chassis.c` 开头）

| 参数 | 值 | 说明 |
|---|---|---|
| `CHASSIS_LAYOUT_X` | 1 | X 型布局，轮子在四个角 |
| 轮半径 / 轴距 / 轮距 | 75 mm / 210 mm / 210 mm | |
| `CHASSIS_MAX_WHEEL_DEG_S` | 4000 | |
| `CHASSIS_CURRENT_LIMIT_A` | 10 | 单轮电流限幅 |
| `CHASSIS_LINEAR_ACCEL_MPS2` | 30 | 车体线加速度斜坡 |
| `CHASSIS_FF_J_A_PER_DEG_S2` | 4.80e-4 | 前馈惯量项（实测） |
| `CHASSIS_FF_ACCEL_TAU_S` | 0.005 | 目标角加速度一阶低通 |
| PID | kp 0.004 / ki 0.02 / kd 0 | 四轮相同，积分限幅 ±2 A |

C620 ID 映射（实测，非顺序）：**A=1、B=4、C=2、D=3**，A/C 与 B/D 分别对角。

---

## 已知问题

- **ID1 电调偶发掉线**：跑 15–20 s 后 A 轮反馈消失，原版固件同样复现，CAN 控制器
  寄存器无错误（TEC/REC=0、非 bus-off），判定为**硬件接触问题**（CAN 插头/线束），
  建议断电量通断或与好轮交叉换线。
- 直行轻微右偏（四轮摩擦不等 + 轮子不平行 + 无 IMU），已加固定偏航偏置
  `APP_YAW_TRIM_PER_MPS = -0.02 rad/s per m/s`，未做标定。
- 无 IMU，自转角度不可闭环；无功率限制。
- 直线功率曲线未测。

---

## 来源

原始工程由同事提供（RM2027CB-OMNI，RoboMaster C 型板最小全向底盘工程）。
本仓库在此基础上增加了前馈补偿、辨识固件与上位机工具链，所有改动见 `git log`。
