/**
 * @file control/controller.h
 * @brief 标量 pull/update/push 控制节点的统一周期执行。
 * @details init 一次后 create 零初始化 static 对象；配置复制，对象、name 和各 context 持续有效。
 * 唯一 AboveNormal 线程按登记顺序推进，名义周期 1 ms；错过释放点不补算，无时间隔离。
 * 至少提供一个阶段。pull 缺省输入为 0，update 缺省直通输入，push 可空；本轮数据使用局部变量。
 * 回调在控制线程锁外执行，须有界、不阻塞，不调用管理或目标发布接口，不递归计算。
 * context 只供 update/stop/reset；pull_from、push_to 完全不透明，节点不管理设备生命周期。
 * 浮点输入、配置与状态须有限，不检查 NaN/Inf。单位由回调及连接双方约定。
 *
 * 有 update 时必须发布尚未到期的参考；setReference/clearReference 由所属业务任务串行调用。
 * 每轮先处理请求，再计算本轮未处理请求的 RUNNING 节点；启动首轮名义 dt，其后为实际间隔。
 * start/stop/reset 每对象一个请求槽，0 接受、-1 拒绝，不等待、不覆盖、不取消。
 * stop 使输出和参考失效，仅调用 update 的 stop；reset 先 stop 再 reset，失败再 stop。
 * 首故障保持到成功 reset；FAULT 不自动恢复。节点停止不撤回设备命令，不表示机械安全输出。
 * 设备保护和恢复归驱动/设备所属流程；连接执行器必须保留驱动的命令期限。
 *
 * status、input、output 仅供只读观察；业务整组复制用调度锁，input/output 不作为跨线程连接。
 * controller_pullOutput 在控制线程读取上游最新有效输出，允许相邻轮次错位；按依赖顺序登记，禁止环。
 * 停止、故障、待处理请求或尚未产出结果的上游拒绝读取；框架不自动排序或启停依赖。
 * 非法参数、重复登记、容量耗尽和回调内管理操作调用 debug_panic。
 */
#ifndef RMCB_CONTROLLER_H_
#define RMCB_CONTROLLER_H_
#include <stdbool.h>
#include <stdint.h>

/** 静态登记容量。 */
#define CONTROLLER_CAPACITY 16U
/** 名义周期，ms。 */
#define CONTROLLER_PERIOD_MS 1U

/** 仅当前回调有效的只读周期信息。 */
typedef struct {
  uint32_t sequence; /**< 同轮各节点相同，自然回绕；不用于拒绝相邻轮次结果。 */
  float dt_s;        /**< 实际间隔，s；启动首轮为名义周期。 */
} controller_cycle_t;
/** 读取输入；成功 0、失败 -1；成功时必须写 input，失败保留 input。 */
typedef int (*controller_pull_fn)(void *from, const controller_cycle_t *cycle, float *input);
/** 推进算法；成功 0、失败 -1；成功时必须写 output，失败不得提交设备命令。 */
typedef int (*controller_update_fn)(void *context, const controller_cycle_t *cycle, float reference, float input,
                                    float *output);
/** 提交输出；成功 0、失败 -1；不表示设备执行确认。 */
typedef int (*controller_push_fn)(void *to, const controller_cycle_t *cycle, float output);
/** 仅作用于 update context 的生命周期操作，成功 0、失败 -1；NULL 视为成功。 */
typedef int (*controller_lifecycle_fn)(void *context);
/** 固定配置，create 时复制；未使用阶段对应对象指针须为空。 */
typedef struct {
  const char *name;              /**< 非空实例名。 */
  controller_pull_fn pull;       /**< 可选输入操作。 */
  void *pull_from;               /**< 输入来源，不透明，可空。 */
  controller_update_fn update;   /**< 可选核心计算。 */
  void *context;                 /**< update/stop/reset 的上下文，可空。 */
  controller_lifecycle_fn stop;  /**< 可选算法停止，不处理 pull_from/push_to。 */
  controller_lifecycle_fn reset; /**< 可选算法复位。 */
  controller_push_fn push;       /**< 可选输出操作。 */
  void *push_to;                 /**< 输出去向，不透明，可空。 */
  float maxInterval_s;           /**< 最大实际计算间隔，s；0 不设上限，非负。 */
} controller_config_t;
/** 节点生命周期。 */
typedef enum {
  CONTROLLER_STOPPED, /**< 不推进计算。 */
  CONTROLLER_RUNNING, /**< 周期计算。 */
  CONTROLLER_FAULT,   /**< 锁定至成功复位。 */
} controller_state_t;
/** 首故障定位，不描述设备安全状态。 */
typedef enum {
  CONTROLLER_ERROR_NONE,
  CONTROLLER_ERROR_PULL,
  CONTROLLER_ERROR_UPDATE,
  CONTROLLER_ERROR_PUSH,
  CONTROLLER_ERROR_STOP,
  CONTROLLER_ERROR_RESET,
} controller_error_t;
/** 异步请求类型。 */
typedef enum {
  CONTROLLER_ACTION_NONE,
  CONTROLLER_ACTION_START,
  CONTROLLER_ACTION_STOP,
  CONTROLLER_ACTION_RESET,
} controller_action_t;
/** 只读异步状态，只有模块写入。 */
typedef struct {
  controller_state_t state;       /**< 当前状态。 */
  controller_error_t error;       /**< 首故障，成功 reset 清除。 */
  bool requestPending;            /**< 已接受请求尚未完成。 */
  controller_action_t lastAction; /**< 最近完成操作，初态 NONE。 */
  bool lastActionSucceeded;       /**< 最近操作是否成功。 */
} controller_status_t;
/** 调用方静态存储，禁止复制、移动、重复登记或修改内部字段。 */
typedef struct {
  volatile controller_status_t status; /**< 只读状态，volatile 不保证跨字段一致。 */
  volatile float input;                /**< 最近成功取得的输入，单位由 pull 约定。 */
  volatile float output;               /**< 最近成功完成阶段的输出，stop/reset/故障清零。 */
  /** @cond CONTROLLER_STORAGE */
  controller_config_t config;
  controller_action_t pending;
  uint64_t lastComputed_us;
  float reference;
  uint32_t referenceExpiresAt_ms;
  bool referenceValid;
  bool outputValid;
  bool first;
  /** @endcond */
} controller_t;
/** 创建唯一 AboveNormal 线程，栈 1024 个 32 位字；重复或创建失败停机。 */
void controller_init(void);
/** 登记对象，允许其他节点运行时追加。
 * @param controller 零初始化 static 对象。
 * @param config 非空配置，至少一个阶段非空。
 */
void controller_create(controller_t *controller, const controller_config_t *config);
/** 发布最新参考，允许在 start 前发布；不自动启动。
 * @param controller 已登记且有 update 的节点。
 * @param value 有限目标，单位由 update 约定。
 * @param expiresAt_ms 绝对 RTOS 毫秒期限，未来距离须小于 2^31 ms；到期返回 UPDATE 故障。
 */
void controller_setReference(controller_t *controller, float value, uint32_t expiresAt_ms);
/** 使参考失效，不取消已接受请求；下一次 update 拒绝无效目标。
 * @param controller 已登记且有 update 的节点。
 */
void controller_clearReference(controller_t *controller);
/** 接受 STOPPED 节点启动，不清算法历史。
 * @param controller 已登记对象。
 * @return 0 接受，-1 状态不允许或槽忙。
 */
int controller_start(controller_t *controller);
/** 停止推进，仅调用 update stop，不提交设备安全输出；FAULT 保留。
 * @param controller 已登记对象。
 * @return 0 接受，-1 槽忙。
 */
int controller_stop(controller_t *controller);
/** 接受 STOPPED/FAULT；先停止，再复位 update context，不复位设备。
 * @param controller 已登记对象。
 * @return 0 接受，-1 状态不允许或槽忙。
 */
int controller_reset(controller_t *controller);
/** 可直接绑定 pull 的上游读取操作，仅供控制线程调用，不推进上游。
 * @param from 已登记的上游 controller_t。
 * @param cycle 当前轮次，不检查与上游轮次相等。
 * @param input 非空输出；失败保留。
 * @return 0 最新输出有效，-1 未产出、停止、故障或请求未完成。
 */
int controller_pullOutput(void *from, const controller_cycle_t *cycle, float *input);
#endif
