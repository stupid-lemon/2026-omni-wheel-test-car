/**
 * @file device/ist8310.h
 * @brief IST8310 磁场测量接口。
 *
 * @details
 * 使用 bsp/i2c 和 bsp/gpio 复位接口；初始化后由同一 RTOS
 * 任务串行读取。单次测量包含阻塞等待，不适合直接放入高频控制任务。
 */

#ifndef RMCB_IST8310_H_
#define RMCB_IST8310_H_

/** 未校准的传感器坐标系磁场，不包含安装矩阵、硬铁或软铁补偿。 */
typedef struct {
  float mag[3]; /**< X/Y/Z，单位 µT，0.3 µT/LSB */
} ist8310_sample_t;

/** 触发单次测量，等至少 6 ms 后最多检查就绪 5 次，单次 I2C 超时 10 ms。
 * NULL 或未初始化调用 panic；通信错误沿用 I2C 统计。含阻塞等待，节拍与时间戳归上层。
 * @param[out] sample 传感器坐标系三轴磁场，µT；必须非空，失败保留输出。
 * @return 0 成功；-1 通信失败、未就绪或数据覆盖。
 */
int ist8310_read(ist8310_sample_t *sample);

#endif /* RMCB_IST8310_H_ */
