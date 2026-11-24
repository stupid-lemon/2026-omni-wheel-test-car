/**
 * @file control/controller.h
 * @brief 标量 pull/update/push 控制节点的统一周期执行。
 * @details init 一次后 create 零初始化 static 对象；配置复制，对象和各 context 持续有效。
 * 唯一 AboveNormal 线程按登记顺序推进，名义周期 1 ms；错过释放点不补算，无时间隔离。
 * 至少提供一个阶段。pull 缺省输入为 0，update 缺省直通输入，push 可空；本轮数据使用局部变量。
 * 回调在控制线程锁外执行，须有界、不阻塞，不调用管理或目标发布接口。串级计算只允许沿绑定关系推进。
 * 每个阶段的 func、stop 和 reset 共用该阶段的对象指针，节点不隐式管理设备生命周期。
 * 浮点输入、配置与状态须有限，不检查 NaN/Inf。单位由回调及连接双方约定。
 *
 * 有 update 时必须持有有效参考；start、setReference 由所属业务任务串行调用。
 * 每轮按登记顺序处理停止、复位或 RUNNING 节点的计算；pull、update、push 共用以秒计的 dt_s，启动首轮为名义周期，其后为实际间隔。
 * start 立即进入 RUNNING；stop 和 reset 的钩子由控制线程执行。
 * stop 使输出和参考失效，按 push、update、pull 顺序执行。reset 先 stop，再按 pull、update、push 顺序复位；复位失败后再次 stop。
 * 同一组的钩子全部执行，任一失败则该组失败。
 * 被动节点由其驱动节点独占，先登记被动节点，只启停或复位根节点。
 * FAULT 仅接受 reset。节点停止不撤回设备命令，不表示机械安全输出。
 * 设备保护和恢复归驱动/设备所属流程；连接执行器必须保留驱动的命令期限。
 *
 * state、input、output 仅供只读观察；业务整组复制用调度锁，input/output 不作为跨线程连接。
 * 非法参数、重复登记、容量耗尽和回调内管理操作调用 debug_panic。
 */
#ifndef RMCB_CONTROLLER_H_
#define RMCB_CONTROLLER_H_
#include <stdint.h>

/** 静态登记容量。 */
#define CONTROLLER_CAPACITY 16U
/** 名义周期，ms。 */
#define CONTROLLER_PERIOD_MS 1U

/** 读取输入，成功返回 0 并写入 output，失败返回 -1 并保留 output。 */
typedef int (*controller_pull_f)(void *context, float dt_s, float *output);
/** 推进算法，成功返回 0 并写入 output，失败返回 -1 并保留 output，不提交设备命令。 */
typedef int (*controller_update_f)(void *context, float dt_s, float reference, float input, float *output);
/** 提交 input，成功返回 0，失败返回 -1；成功语义由提交接口约定。 */
typedef int (*controller_push_f)(void *context, float dt_s, float input);
/** 接收所属阶段对象指针的生命周期操作，成功 0、失败 -1；NULL 视为成功。 */
typedef int (*controller_hook_f)(void *context);
typedef struct controller controller_t;

/** 输入阶段；func、stop、reset 共用 context，未指定的钩子为空。 */
typedef struct {
  controller_pull_f func; /**< 可选输入操作。 */
  void *context;          /**< 输入来源，可空。 */
  controller_hook_f stop;
  controller_hook_f reset;
} controller_pull_t;

/** 计算阶段；func、stop、reset 共用 context，未指定的钩子为空。 */
typedef struct {
  controller_update_f func; /**< 可选核心计算。 */
  void *context;            /**< 算法对象，可空。 */
  controller_hook_f stop;
  controller_hook_f reset;
} controller_update_t;

/** 输出阶段；func、stop、reset 共用 context，未指定的钩子为空。 */
typedef struct {
  controller_push_f func; /**< 可选输出操作。 */
  void *context;          /**< 输出去向，可空。 */
  controller_hook_f stop;
  controller_hook_f reset;
} controller_push_t;

/** 固定配置，create 时复制；省略阶段时可将其子结构置零。 */
typedef struct {
  controller_pull_t pull;
  controller_update_t update;
  controller_push_t push;
} controller_config_t;
/** 节点生命周期。 */
typedef enum {
  CONTROLLER_STOPPED, /**< 不推进计算。 */
  CONTROLLER_RUNNING, /**< 周期计算。 */
  CONTROLLER_FAULT,   /**< 锁定至成功复位。 */
  CONTROLLER_PASSIVE,   /**< 首次被动推进后仅由上游驱动。 */
  CONTROLLER_RESETTING, /**< 已受理复位，等待控制线程完成。 */
  CONTROLLER_STOPPING,  /**< 已受理停止，等待控制线程完成。 */
} controller_state_t;
/** 调用方静态存储，禁止复制、移动、重复登记或修改内部字段。 */
struct controller {
  volatile controller_state_t state;       /**< 当前状态。 */
  volatile float input;                /**< 最近成功取得的输入，单位由 pull 约定。 */
  volatile float output;               /**< 最近成功完成阶段的输出，stop/reset/故障清零。 */
  /** @cond CONTROLLER_STORAGE */
  controller_config_t config;
  uint64_t lastComputed_us; /**< 最近成功计算的起点；UINT64_MAX 表示尚无有效输出。 */
  float reference;
  /** @endcond */
};
/** 创建唯一 AboveNormal 线程，栈 1024 个 32 位字；重复或创建失败停机。 */
void controller_init(void);
/** 登记对象，允许其他节点运行时追加。
 * @param controller 零初始化 static 对象。
 * @param config 非空配置，至少一个阶段非空。
 */
void controller_create(controller_t *controller, const controller_config_t *config);
/** 更新最新参考；成功提交的 start 请求会设置初始参考。
 * @param controller 已登记且有 update 的节点。
 * @param value 有限目标，单位由 update 约定。
 */
void controller_setReference(controller_t *controller, float value);
/** 接受 STOPPED 节点启动；有 update 时同时发布初始参考，不清算法历史。
 * @param controller 已登记对象。
 * @param reference 有限初始参考；绑定参考节点时传给该节点。
 * 无 update 时忽略 reference，可传 0。
 * @return 0 接受，-1 状态不允许或请求待处理。
 */
int controller_start(controller_t *controller, float reference);
/** 业务任务停止根节点：RUNNING 进入 STOPPING，停止钩子完成后进入 STOPPED 或 FAULT。
 * 已停止的根节点直接返回成功。作为串级 push.stop 钩子时，在控制线程同步执行下游停止阶段，
 * 保留下游的 STOPPED 或 PASSIVE 状态。
 * @param context 已登记的 controller_t 对象指针。
 * @return 业务调用：0 已受理或已停止，-1 拒绝；串级调用：0 成功，-1 停止钩子失败。
 */
int controller_stop(void *context);
/** 业务任务复位 STOPPED 或 FAULT 根节点：立即进入 RESETTING，成功后进入 RUNNING 并从下一轮开始计算，失败进入 FAULT。
 * 停止阶段清零参考值，业务可通过 controller_setReference 更新目标。
 * 作为串级 push.reset 钩子时，在整条链完成停止后同步执行下游复位，保留下游的 STOPPED 或 PASSIVE 状态。
 * @param context 已登记的 controller_t 对象指针。
 * @return 业务调用：0 已受理，-1 拒绝；串级调用：0 成功，-1 复位钩子失败。
 */
int controller_reset(void *context);
/** 按需推进已绑定的被动参考节点，使用 target 和调用方 dt_s。成功写入输出，失败保留输出。
 * 仅供控制线程推进当前节点直接绑定的子节点；成功返回 0，失败返回 -1。
 */
int controller_pullOutput(controller_t *controller, float dt_s, float target, float *output);
/** 可绑定 push.func，将输出作为已绑定的被动下游节点的参考，并用本轮 dt_s 推进下游。
 * push.context 指向先登记的下游节点；成功返回 0，失败返回 -1。
 */
int controller_pushOutput(void *context, float dt_s, float reference);

/** 构造串级输出阶段；node_ptr 为先登记的 controller_t *，同时绑定停止和复位。 */
#define CONTROLLER_PUSH_CONTROLLER(node_ptr) \
  ((controller_push_t){.func = controller_pushOutput, .context = (node_ptr), \
                       .stop = controller_stop, .reset = controller_reset})
#endif
