/**
 * @file debug/vofa.h
 * @brief 基于 RTT 的 JustFloat 遥测接口。
 *
 * @details
 * 数据所属组件负责周期发送，不改变采样或业务周期。发送失败时丢弃该帧，下一周期继续，不等待重试。
 * 切换通道布局后重新连接上位机。JustFloat 不含时间戳，丢帧后横轴不能作为精确采样时间。
 * 主机连接操作见仓库根目录 docs/vofa.md。
 */

#ifndef RMCB_VOFA_H_
#define RMCB_VOFA_H_

#include <stddef.h>

/** 每帧允许的最大浮点通道数。 */
#define VOFA_MAX_CHANNELS 16U

/** 初始化 RTT 上行通道 1（2048 B，非阻塞整帧丢弃），不修改日志通道 0。
 * 任务上下文调用一次；初始化失败或重复初始化调用 debug_panic。
 * 无内部任务、无动态分配、不提供反初始化。 */
void vofa_init(void);

/** 发送小端 float 数组及帧尾 00 00 80 7F；未初始化、空指针或通道越界调用 debug_panic。
 * 任务上下文串行调用，values 仅需在调用期间有效；会话内固定通道数和顺序。
 * 调用方保证通道值为有限数，接口不做有限性检查。
 * 成功仅表示入缓冲，无时间戳或确认。
 * @param[in] values 有限的通道值数组，非空。
 * @param[in] count 通道数，范围 1..VOFA_MAX_CHANNELS。
 * @return 0 成功入缓冲；-1 缓冲不足，整帧丢弃。
 */
int vofa_send(const float *values, size_t count);

#endif /* RMCB_VOFA_H_ */
