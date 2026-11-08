/**
 * @file motor/service.h
 * @brief DJI 和达妙的统一发送任务。
 */
#ifndef RMCB_MOTOR_SERVICE_H_
#define RMCB_MOTOR_SERVICE_H_

/** 在 RTOS 任务中、调度未锁定时调用一次，然后通过 motor_dji_create 或 motor_dm_create 登记电机。
 * 创建 AboveNormal 优先级 motor 线程，栈 512 个 32 位字，周期 1 ms；创建失败停机。
 * 初始化不登记电机；空线程不提交 CAN 帧。后续登记通过内部调度锁同步，可在运行期追加。
 * 登记后自动开始组帧、协议核对、请求重试与 CAN 非阻塞提交，可能先于登记接口返回。
 * 业务只读取反馈、提交目标与请求启停，不自行推进通信。
 * 普通提交的目标持续有效；DJI 可用 motor_dji_submitUntil 设置电流截止时间，调用方负责目标来源的有效期。
 */
void motor_init(void);

#endif /* RMCB_MOTOR_SERVICE_H_ */
