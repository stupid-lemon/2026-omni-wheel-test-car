# 控制框架概念说明

本文从**负反馈控制环路中的数据流**出发，解释本框架中几个核心抽象的含义与命名，而不是讲具体如何调用 API。

核心术语统一为：

* **参考信号**（reference）
* **控制器**（controller）
* **控制器输出**（controller output）
* **数据源**（data source）
* **输出绑定**（output binding）

本框架侧重实现 **MISO（多输入单输出）控制器**：
控制器接受若干参考信号和测量信号，内部演化状态，输出一个标量控制量；最终由执行器对该控制量做具体解释和驱动。

---

## 1. 控制周期与运行时（Control Runtime）

控制逻辑按固定的**控制周期**离散运行。周期长度 `Ts` 由用户决定：

* 某些控制器（如 PID）在初始化时显式给出 `Ts` 参数；
* 若控制器被**绑定到控制运行时**（`ControlRuntime`），则**必须保证**调用 `control_runtime_step()` 的周期与控制器内部假定的 `Ts` 一致，否则性能和稳定性不再有理论保障。

运行时负责两件事：

1. 在每个控制周期调用 `controller_step_all()`，推进所有已注册控制器的内部状态；
2. 在所有控制器 step 完成后，统一读取每个控制器的**控制器输出**，进行限幅并写入对应的**输出绑定**。

> **注意**：执行器（电机驱动、力矩输出等）不属于控制器设计本身，只是在输出绑定之后解释这个标量输出。

---

## 2. 控制器抽象：`Controller`（基类）

### 2.1 抽象角色

从“面向对象”的角度，`Controller` 是一个**抽象基类**，代表负反馈回路中的离散时间控制单元。它暴露的能力包括：

* 接收**参考信号**（位置/速度参考）
* 接收**测量数据**（位置/速度测量）
* 按控制周期更新内部状态
* 提供当前的**控制器输出**
* 支持启用/禁用与状态重置

这些能力通过 `ControllerVTable` 中的虚函数实现：

```c
typedef struct ControllerVTable {
    void  (*set_reference)(void *ctx, const ctrl_ref_t *ref);
    void  (*ingest_measurement)(void *ctx, const ctrl_meas_t *meas);
    void  (*step)(void *ctx);
    float (*get_output)(void *ctx);

    void (*reset)(void *ctx);
    void (*enable)(void *ctx, bool en);
} ControllerVTable;

typedef struct Controller{
    const ControllerVTable *vt;
    void *ctx;
    bool enabled;
} Controller;
```

### 2.2 抽象语义

* **参考信号接口** `set_reference`
  将新的**参考信号**写入控制器（例如位置/速度参考）。控制器内部如何使用这些参考量，由具体子类决定。

* **测量接入接口** `ingest_measurement`
  将**数据源**（传感器/估计）的测量结果提供给控制器。
  控制器内部可以选择直接使用，也可以延迟到 `step()` 时再处理。

* **单步推进** `step`
  表示“执行一个控制周期的计算”：

  * 计算参考与测量之间的误差；
  * 更新积分/滤波等内部状态；
  * 生成新的控制器输出，供外部读取。
    `step` 不直接返回输出，而是仅更新内部状态。

* **查询控制器输出** `get_output`
  返回**上一次 `step()` 计算完成后**的标量控制量，单位为**工程单位**（例如电流命令、力矩命令等）。
  执行器如何解释这个标量属于更外层的封装（输出绑定和驱动）。

* **重置** `reset`
  清空内部状态（积分、历史误差、滤波状态等），但**不改变启用状态**。
  用于例如模式切换、异常恢复等场景。

* **启用/禁用** `enable` + `enabled`

  * `enabled = false` 时，控制器**不会参与控制**：

    * `step()` 会被运行时跳过或内部直接返回；
    * 输出强制为 `0.0f`（“不出力”）。
  * `enabled = true` 时，由运行时按周期调用 `step()`。

> 从数据流的视角，`Controller` 是一个 MISO 块：
>
> * 输入：参考信号 `ref` + 测量数据 `meas`
> * 内部：根据子类实现更新状态
> * 输出：标量控制量 `u`

---

## 3. 参考信号：`ctrl_ref_t` 与可选轨迹规划层

### 3.1 参考信号结构：`ctrl_ref_t`

控制器使用的**参考信号**统一封装为：

```c
typedef enum {
    CTRL_MASK_X_REF  = 1u << 0, // x reference valid
    CTRL_MASK_V_REF  = 1u << 1, // v reference valid
    CTRL_MASK_X_MEAS = 1u << 2, // x measure valid
    CTRL_MASK_V_MEAS = 1u << 3, // v measure valid
} ctrl_mask_t;

typedef struct {
    float x_ref;   // 位置参考，例如角度或线位移
    float v_ref;   // 速度参考，例如角速度或线速度
    uint32_t mask; // 哪些参考量有效
} ctrl_ref_t;
```

语义：

* `x_ref`：**位置参考**，例如角度（rad/deg）、线位移等，单位由具体执行器决定；
* `v_ref`：**速度参考**，例如角速度（rad/s）或线速度（m/s）；
* `mask`：标记哪些字段有效：

  * `CTRL_MASK_X_REF`：`x_ref` 有效；
  * `CTRL_MASK_V_REF`：`v_ref` 有效。

控制器子类可以只使用其中一部分（例如仅位置环或仅速度环）。

### 3.2 设置参考 vs 轨迹规划（可选）

在概念上，“设置控制目标”可以分两层：

1. **直接设参考信号**（参考层）：
   用户直接构造 `ctrl_ref_t` 并调用 `Controller::set_reference()`：

   * 适用于简单场景或已经外部处理过的参考值；
   * 控制器在下一个 `step()` 中直接使用这些目标。

2. **经由轨迹规划器生成参考**（轨迹层，可选）：
   对于需要**限速/限加速度**的对象（如机械臂关节），用户更希望设置的是“**目标点**”，而不是瞬时参考。
   在这种情况下，可以在控制器之上引入一个**轨迹规划器**（planner）：

   * 输入：目标位置 / 约束（速度上限、加速度上限等）；
   * 内部：按时间生成一条平滑轨迹；
   * 输出：每个周期的 `ctrl_ref_t`（`x_ref(t), v_ref(t)`）；
   * 控制器只关心当前周期的参考量，不关心轨迹细节。

在文档中，轨迹规划器可以被理解为：

> “站在 Controller 之上的一个**参考生成器**，负责把离散目标转换成可跟踪的、物理上合理的参考信号。”

是否使用轨迹规划器是**可选策略**，不改变 Controller 抽象本身的语义。

---

## 4. 数据源：`DataSource` / `MeasProvider`

### 4.1 测量数据结构：`ctrl_meas_t` / `meas_sample_t`

控制器内部使用的测量数据统一封装为：

```c
typedef struct {
    float x_meas;   // 测得位置
    float v_meas;   // 测得速度
    uint32_t mask;  // 哪些测量有效
} ctrl_meas_t;

typedef struct {
    float x_meas;
    float v_meas;
    uint32_t mask;
} meas_sample_t;
```

语义与参考类似：

* `x_meas`：测得的位置；
* `v_meas`：测得的速度；
* `mask`：

  * `CTRL_MASK_X_MEAS`：`x_meas` 有效；
  * `CTRL_MASK_V_MEAS`：`v_meas` 有效。

### 4.2 数据源抽象：`MeasProvider`

**数据源**是对“测量通道”的抽象，用于从各种实际传感器或估计模块中读取 `meas_sample_t`：

```c
typedef struct MeasProviderVTable {
    bool (*read)(void *ctx, meas_sample_t *out);
} MeasProviderVTable;

typedef struct MeasProvider {
    const MeasProviderVTable *vt;
    void *ctx;
} MeasProvider;

static inline bool meas_provider_read(MeasProvider *p, meas_sample_t *out) {
    return (p && p->vt && p->vt->read) ? p->vt->read(p->ctx, out) : false;
}
```

典型的实现例如：

```c
typedef struct {
    volatile DJIMotor *m;
    float v_scale;
    float x_scale;
    uint8_t feed_v : 1;
    uint8_t feed_x : 1;
} DJIMotorProvCtx;
```

* 从电机编码器、IMU 等多个物理通道中合成统一的 `x_meas/v_meas`；
* 按比例系数 `x_scale/v_scale` 转换到控制器使用的工程单位。

**设计意图**：

* 控制器本身不关心测量来自哪里，只和 `ctrl_meas_t` 这一种格式打交道；
* 数据源负责把“电机/IMU/估计器”的世界变成“控制器能理解的测量”。

### 4.3 推模式 vs 拉模式（概念）

从数据流角度看，控制器可以有两种测量获取方式：

1. **推模式（push）**：
   用户在自己的任务线程里获取测量值，构造 `ctrl_meas_t` 并调用 `ingest_measurement()`。
   代码示意（工具函数实现）：

   ```c
   static inline void controller_ingest_vmeas(Controller *c, float vmeas) {
   	if (!c) return ;
   	ctrl_meas_t m = { .x_meas = 0.0f, .v_meas = vmeas, .mask = CTRL_MASK_V_MEAS };
   	if (c->vt && c->vt->ingest_measurement) c->vt->ingest_measurement(c->ctx, &m);
   }
   ```

2. **拉模式（pull）**：
   控制器内部持有一个 `MeasProvider` 指针，在 `step()` 前自动调用 `meas_provider_read()` 拉取最新样本。
   代码示意：

   ```c
   if (p->provider && p->prefer_pull && meas_provider_read(p->provider, &s)) {
       if (s.mask & CTRL_MASK_V_MEAS) p->meas.v_meas = s.v_meas;
       if (s.mask & CTRL_MASK_X_MEAS) p->meas.x_meas = s.x_meas;
       p->meas.mask = s.mask;
   }
   ```

当前习惯是“一控制器一数据源”，虽然抽象上允许一个数据源服务多个控制器。

---

## 5. 控制器输出与输出绑定：`CtrlBinding`

### 5.1 控制器输出概念

对本框架来说，“控制器输出”是**控制器计算出的标量控制量**，以浮点形式表示，例如：

* 电机电流指令
* 力矩指令
* 速度/位置增量等

控制器只负责给出这个标量，不负责解释它如何被写入电机寄存器或发送到总线。

### 5.2 输出绑定抽象：`CtrlBinding`

输出绑定用于描述“**控制器输出写到哪里**”：

```c
typedef enum {
    CTRL_SLOT_INT16, /**< 输出转换为 int16_t（如电机电流数组） */
    CTRL_SLOT_FLOAT, /**< 输出保留为 float */
} CtrlSlotType;

typedef struct {
    Controller *ctrl;   // 绑定的控制器（不拥有其生命周期）
    float out_limit;    // 对 float 输出的对称限幅

    CtrlSlotType type;  // 槽位类型

    union {
        volatile int16_t *i16; // int16 槽位，比如 CAN 电流数组
        volatile float   *f32; // float 槽位
    } slot;
} CtrlBinding;
```

运行时逻辑：

1. 每个周期先 `controller_step_all()`，推进所有控制器；
2. 再遍历所有 `CtrlBinding`：

   * 调 `get_output()` 取出控制器输出（float）；
   * 做运行时层面的安全限幅 `[-out_limit, +out_limit]`；
   * 根据 `type` 写入相应的槽位（int16/float）。

> 这一层才是真正与执行器发生关系的地方：
> 控制器输出的 float 通过输出绑定被写入“电流数组”、“力矩变量”等，供底层驱动或中断使用。
> 控制器本身并不知道它的输出最终驱动的是哪一个具体执行器。

当前设计为**单输出系统**：每个 `Controller` 通过若干 `CtrlBinding` 影响一个标量输出槽位。

---

## 6. 具体控制器子类（名字与角色）

在上述抽象下，当前实现了两类控制器子类：**PID** 和 **PVI**。它们都通过 `ControllerVTable` 接入统一接口。

### 6.1 PID 控制器：经典位置/速度环

PID 子类是“最经典的单环 PID 控制器”，支持两种工作模式：

* 位置环（position plant）：使用 `x_ref` 与 `x_meas`；
* 速度环（velocity plant）：使用 `v_ref` 与 `v_meas`。

典型流程（仅说明行为，不展开实现细节）：

1. 根据当前模式计算误差：

   * 位置模式：`err = x_ref - x_meas`
   * 速度模式：`err = v_ref - v_meas`
2. 对误差做：比例、积分（带积分限幅）、导数；
3. 将这三部分加权相加得到控制器输出，并在控制器内部做一次输出限幅；
4. 输出通过 `get_output()` 被运行时读取并写入绑定槽位。

`PIDParams` 中通常包含：

* `Kp, Ki, Kd`：三项增益；
* `integral_limit`：积分限幅；
* `out_limit`：控制器内部输出限幅；
* `Ts`：控制周期，用于离散积分和导数计算。

> 从名字上，PID 就是传统的“比例–积分–微分”控制器，用于单状态量（位置或速度）的闭环控制。

### 6.2 PVI 控制器：Position–Velocity controller with Integral action

**PVI 控制器**是一个针对二阶对象（位置–速度）的控制器，名称来源于：

> **Position–Velocity controller with Integral action，简称 PVI（队内约定名）**

它面向的场景是“**显式同时使用位置和速度两个状态量的情况**”，例如：

* 关节伺服（位置和速度状态都重要）；
* 轮子/云台等二阶系统。

行为上，PVI 控制器：

1. 同时使用位置误差与速度误差：

   * `xerr = x_ref - x_meas`
   * `verr = v_ref - v_meas`
2. 对位置误差做比例与积分（消除静差）；
3. 对速度误差做比例反馈（类似于“阻尼”或状态反馈中的速度通道）；
4. 三部分累加得到控制器输出，并在内部做输出限幅。

从控制理论视角看，PVI 可以看成是：

> 对“位置、速度”这两个状态做反馈，再叠加一个“位置误差积分”的**状态反馈式控制器**，
> 只是本框架中为了工程使用方便，把这种结构起名为 PVI 作为队内约定缩写。

与 PID 相比：

* PID：通常针对单一误差（位置或速度）做 P/I/D；
* PVI：**显式区分位置误差与速度误差**，分别配置增益，更适合直接把二阶物理系统（位置–速度）作为设计对象来调节。

---

## 7. 启用/禁用与重置行为小结

* **启用状态 `enabled` / `enable()`**：

  * 当 `Controller.enabled == false` 时：

    * 运行时不会对该控制器调用有意义的 `step()`；
    * 控制器输出被视为 `0.0f`。
* **重置 `reset()`**：

  * 清空控制器内部状态，例如：

    * 积分项；
    * 上一周期误差；
    * 内部输出缓存；
  * 不改变 `enabled` 状态。
    即：可以重置一个仍然启用的控制器，让它从“干净的内部状态”重新开始控制。

---

## 8. 框图示意

```
reference signal (ctrl_ref_t)
        |
        |   (set_reference / goal)
        v
+------------------+      measurement signal
|    Controller    |  (meas_sample_t → ctrl_meas_t)
|   (PID / PVI…)   |<-------------------------+
+------------------+                          |
        |   controller output float u         |
        v                                     |
+------------------+                          |
|  OutputBinding   |                          |
|   (CtrlBinding)  |                          |
+------------------+                          |
        | write into slots                    |
        v                                     |
  int16_t / float slots                       |
        | flush into hardware                 |
        v                                     |
+------------------+     Physical World       |
|    Actuator      |------------------------->|
+------------------+                          |
        |                                     |
        v                                     |
+------------------+     Measure / Estimate   |
|   DataSource     |<-------------------------+
| (MeasProvider +  |
|     Sensor)      |
+------------------+
        |
        v
  meas_sample_t / ctrl_meas_t
       (x_meas, v_meas)

```