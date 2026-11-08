/**
 * @file debug/log.h
 * @brief 组件级 panic 记录入口
 *
 * @details
 * debug_log 与 debug_panic 仅供任务串行调用，不可重入；共享 128 B 格式化缓冲。
 * 调用方保证 format 非 NULL，接口不重复检查。
 * RTT 通道 0 非阻塞输出，可能丢失或交错，不能作为无损遥测或完整故障顺序证明。
 * 前缀含 32 位回绕毫秒时间（节拍 1 kHz）、无路径文件名、行号与函数，并以换行结束。
 * 正文最多 127 B，超长截断；普通日志不补换行，panic 追加换行后停机。
 * 格式与浮点能力取决于 C 库和链接选项；不编译 SEGGER_RTT_printf.c，不重定向 printf syscall。
 */

#ifndef RMCB_DEBUG_H_
#define RMCB_DEBUG_H_

/**
 * @brief 记录 panic 调用位置和消息，然后转入 core/panic 最终停机。
 * @param[in] line 调用行号
 * @param[in] file 文件名
 * @param[in] func 函数名
 * @param[in] format 非 NULL 格式化字符串；格式化正文复制到模块内部静态缓冲
 * @param[in] ... 格式化参数
 * @note 业务使用 debug_panic 宏；任务上下文串行调用，不可重入，无动态分配，不返回。
 *       内部保存截断正文，输出后传给 panic_ 停机。
 */
void debug_panic_(int line, const char *file, const char *func, const char *format, ...);

/** 自动补充调用位置后进入 panic。 */
#define debug_panic(...) debug_panic_(__LINE__, __FILE__, __func__, __VA_ARGS__)

/**
 * @brief 记录调用位置并格式化输出到 SEGGER RTT Channel 0。
 * @return 成功时返回包含前缀的实际输出字节数。格式化失败、截断或写入不完整返回 -1。
 * @note 业务使用 debug_log 宏；任务上下文串行调用，不可重入。
 * @param[in] line 调用位置的行号。
 * @param[in] file 调用位置的文件名。
 * @param[in] func 调用位置的函数名。
 * @param[in] format 格式化字符串，必须非 NULL。
 * @param[in] ... 格式化参数。
 */
int debug_log_(int line, const char *file, const char *func, const char *format, ...);

/** 自动补充调用位置后输出日志。 */
#define debug_log(...) debug_log_(__LINE__, __FILE__, __func__, __VA_ARGS__)

#endif /* RMCB_DEBUG_H_ */
