/**
 * @file core/panic.h
 * @brief 板级停机入口。
 */

#ifndef RMCB_PANIC_H_
#define RMCB_PANIC_H_

/**
 * @brief 关闭中断并永久停机。
 * @param[in] line 调用行号，实现不保存
 * @param[in] file 文件名，实现不保存
 * @param[in] func 函数信息，实现不保存
 * @param[in] message 消息，实现不保存
 * @note 本函数不打印、不记录、不返回，只执行关中断和死循环。
 *       可在任务或 ISR 中调用。
 *       调用方应使用 panic(message) 宏，由宏自动补充调用位置。
 */
void panic_(int line, const char *file, const char *func, const char *message);

/** 自动补充调用位置后进入最终停机。 */
#define panic(message) panic_(__LINE__, __FILE__, __func__, (message))

#endif /* RMCB_PANIC_H_ */
