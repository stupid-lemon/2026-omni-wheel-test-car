/**
 * @file debug/panic.h
 * @brief 组件级 panic 记录入口
 *
 * @details
 * debug_panic 仅供 framework_init 完成后的任务串行调用，不可重入。
 * 调用方保证 format 非 NULL，接口不重复检查。
 * 调试记录保存文件名、行号、函数名、启动毫秒数和最多 127 B 的正文。
 */

#ifndef RMCB_DEBUG_PANIC_H_
#define RMCB_DEBUG_PANIC_H_

/**
 * @brief 记录 panic 调用位置和消息，然后转入 core/panic 最终停机。
 * @param[in] line 调用行号
 * @param[in] file 文件名
 * @param[in] func 函数名
 * @param[in] format 非 NULL 格式化字符串；格式化正文复制到模块内部静态缓冲
 * @param[in] ... 格式化参数
 * @note 业务使用 debug_panic 宏；任务上下文串行调用，不可重入，无动态分配，不返回。
 *       内部保存截断正文，设置红灯，再传给 panic_ 停机。
 */
void debug_panic_(int line, const char *file, const char *func, const char *format, ...);

/** 自动补充调用位置后进入 panic。 */
#define debug_panic(...) debug_panic_(__LINE__, __FILE__, __func__, __VA_ARGS__)

#endif /* RMCB_DEBUG_PANIC_H_ */
