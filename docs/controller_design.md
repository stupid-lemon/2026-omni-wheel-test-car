# Controller 统一设计

controller 是标量控制节点，update 是计算核心；pull 和 push 是可选的输入、输出操作。公共契约见 [controller.h](../Framework/Inc/control/controller.h)，工程操作见 [构建](build.md)。

## 配置与对象

```c
static motor_dji_t motor;
static controller_t controller;
static pid_t pid;

static const controller_config_t controllerConfig = {
    .name = "motorExample",
    .pull = controller_dji_pullVelocity,
    .pull_from = &motor,
    .update = controller_pid_update,
    .context = &pid,
    .reset = controller_pid_reset,
    .push = controller_dji_pushCurrent,
    .push_to = &motor,
    .maxInterval_s = 0.01f,
};
```

配置在 create 时复制。对象及其引用保持有效，登记后不移动、复制、销毁或修改内部字段。controller 不创建或管理 pull_from、push_to 的对象，不推断设备种类、连接和生命周期。

context 只传给 update、stop 和 reset。pull_from 只传给 pull，push_to 只传给 push；三个指针可以不同，也可为空。至少提供一个计算阶段，未使用阶段对应对象指针须为空；stop/reset 必须与 update 一同配置。复杂多输入状态可放在自定义 update context 中。

pull 成功写入 input；update 使用 reference、input、dt_s，成功写入 output；push 消费 output。回调成功返回 0，失败返回 -1，均在控制线程锁外执行，须有界、不阻塞，不重入计算或调用管理、目标发布接口。框架不检查浮点有限性。

## 架构与数据流

```mermaid
flowchart TB
  APP[业务线程：按键、模式、遥测] -->|setReference / clearReference| REF[节点限时参考]
  APP -->|start / stop / reset| REQ[单请求槽]
  subgraph CONTROL[唯一 controller 线程]
    REQ --> LOOP[周期与请求处理]
    LOOP --> PULL[pull：pull_from]
    PULL -->|本轮 input| UPDATE[update：context]
    REF --> UPDATE
    UPDATE -->|本轮 output| PUSH[push：push_to]
    LOOP --> LIFE[stop / reset：仅 context]
  end
  MOTOR[motor_dji_t] -->|deg/s| PULL
  PUSH -->|带期限电流 A| MOTOR
  LIFE --> PID[pid_t]
  MOTOR --> DRIVER[驱动命令期限、离线锁定与 CAN 发送]
```

input/output 在本轮使用局部变量，不存在通用信号对象或连接注册表。pull 失败不执行 update/push，update 失败不执行 push。提交失败不回滚算法历史、设备队列或硬件邮箱。

| 阶段组合 | 数据行为 |
|---|---|
| pull + update + push | 完整闭环 |
| pull + update | 读取并计算，保留节点输出 |
| update + push | input 为 0，使用参考或 context 计算后提交 |
| pull + push | input 直接作为 output 转发 |
| pull | 读取值作为节点输出 |
| update | input 为 0，保留计算结果 |
| push | 提交本轮默认值 0；这不是停止操作 |

controller 的 input 为最近成功取得的输入，output 为最近成功完成全部阶段的输出；失败、停止和复位清零 output 并使其无效。它们是只读调试值，不提供跨线程数据同步。业务需要完整状态时用 core/os 调度锁复制 status。

## 周期与登记

robot_main 按业务初始化 motor、controller 等服务，并通过 core/os 创建业务线程；在线程入口创建自身 motor、PID 和 controller。framework_init 保持原有默认初始化路径。

controller_init 创建唯一 AboveNormal（32）线程，栈 1024 个 32 位字。登记容量为 16，可在其他节点运行时追加，无注销、group 或公开 process。只追加的指针表通过 acquire/release 数量发布，本轮数量快照固定成员。

线程名义周期 1 ms，按登记顺序执行，错过释放点不补算。每轮先处理全部待处理请求，再计算本轮未处理请求的 RUNNING 节点。启动首轮使用名义 dt，其后使用本节点的实际计算间隔；maxInterval_s 非零时限制 update 的最大间隔。一个回调阻塞会延迟所有节点，没有时间隔离。

## 参考与串联

有 update 的节点必须通过 controller_setReference 发布参考，包含数值及绝对 RTOS 毫秒期限，未来距离小于 2^31 ms。发布不隐式启动。controller_clearReference 使参考失效；停止、故障和复位也清除参考。快照由短时调度锁同步，无目标队列。目标无效、到期或实际间隔超限记为 UPDATE 故障，不推进算法。

串联可将下游 pull 绑定 controller_pullOutput，pull_from 指向上游节点。读取只在控制线程执行，要求上游 RUNNING、无待处理请求且已有有效结果；失败保留输出。读取最新有效值，不比较轮次，不递归计算。按依赖顺序登记，禁止环；下游先于上游执行时，尚未产出结果会失败，已有效结果则可跨相邻轮次使用。

上游停止、故障或等待请求时，下游读取失败并进入自身 FAULT。下游故障不停止上游，无依赖节点互不影响。依赖启停和恢复由业务编排，不提供整链原子提交。

## 请求与生命周期

每实例一个请求槽，由所属业务线程串行发起。返回 0 表示接受，-1 表示槽忙或状态不允许；不等待、不覆盖、不取消，不自动重发。业务等待超时不能解释为取消。

| 请求 | 接受状态 | 行为 |
|---|---|---|
| start | STOPPED | 转 RUNNING；首轮名义 dt，不清算法历史 |
| stop | 任意状态 | 清除自身参考和输出，仅调用 update stop；原来 FAULT 时保留 |
| reset | STOPPED、FAULT | 先 stop，再 update reset；全部成功后 STOPPED、清首故障 |

stop/reset 为可选钩子，NULL 视为成功。stop 失败不继续 reset；reset 失败后再调用一次 stop，保持 FAULT。计算阶段失败同样清除节点输出、参考并调用 update stop；最初故障保留到成功 reset。没有逐设备的逆序生命周期。

status 只包含 state、error、requestPending、lastAction、lastActionSucceeded。结果和槽释放共同发布，请求执行期间 requestPending 保持 true。不维护安全输出完成标记、独立安全错误、状态 getter 或统计。

## 常用适配函数

[PID 回调](../Framework/Inc/control/pid_adapter.h) 的 controller_pid_update 直接调用现有 pid_step，context 就是 pid_t；controller_pid_reset 用 0 积分初值清理历史。PID 无设备停止动作，stop 留空。没有 adapter_t/config_t、适配器创建或重复的算法状态。

[DJI 回调](../Framework/Inc/control/dji_adapter.h) 的 pullPosition/pullVelocity 读取驱动有效反馈，要求年龄严格小于 10 ms，失败保留输出。位置和速度直接沿用输出轴 deg、deg/s。pushCurrent 调用 motor_dji_submitUntil，命令期限为当前时间加 20 ms；不恢复设备，不访问驱动私有字段。

标准 DJI 回调使用固定的反馈与命令时限；需要其他策略时业务提供回调。算法按 PID 配置限幅，驱动按自身 outputLimit 最终拒绝超限电流，不裁剪、不替换旧的未到期目标。

## 设备生命周期与电机示例

controller_stop 不调用 push，不提交零电流，也不调用 motor_dji_stop。已接受电流保持到驱动命令期限，由驱动处理到期清零、离线锁定和 CAN 待发帧；硬件邮箱帧不能保证撤回。节点停止确认不表示设备安全输出完成或机械静止。

controller_reset 只复位 pid_t，不能解除电机离线。示例先请求节点 reset，确认成功且 STOPPED 后，由业务调用 motor_dji_reset；此时控制线程不再访问该电机。驱动恢复成功才发布新参考、请求 start。驱动恢复失败，节点仍 STOPPED，业务不启动；需再次按键重试，不自动恢复。

业务使用 KEY、异步请求确认和 5 通道遥测。运行目标为 180 deg/s，期限 50 ms；PID 输出和驱动限幅均为 ±5 A，最大控制间隔 10 ms。只有确认 RUNNING 才续期目标；等待 100 ms 超时或再次按键清除参考，并在已接受请求完成后补交 stop，迟到启动不能获得旧目标。

节点和设备保护依赖各自线程运行，主机模拟不能证明硬件总线、机械响应、实时性或栈/heap 余量。
