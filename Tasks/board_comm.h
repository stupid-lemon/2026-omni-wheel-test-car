#ifndef _BOARD_COMM_H
#define _BOARD_COMM_H

#include "func_lib.h"
#include "robot_conf.h"
#include "os.h"
#include "imu.h"
#include "video_trans.h"
#include "board_communicate.h"
#include "main_control.h"

/*=========================================Begin of Users' Data TypeDef ========================================= */
#define CMD_DEMO_TRANS 0x0412
typedef struct __attribute__((packed)) {
	float yaw;
	float pitch;
} demo_trans_t;

#define CMD_MEASURE_DATA_TRANS 0x0411
typedef struct __attribute__((packed)) {
	float gyroYaw;
	int16_t motorSpeed;
} measure_data_trans_t;

#define CMD_CHASSIS_CMD_TRANS 0x0401
typedef struct __attribute__((packed)) {
	int16_t ch_0;
	int16_t ch_1;
	int16_t wheel;
	uint8_t cha_gim_status;
	uint8_t rotate_status;
} chassis_cmd_trans_t;

#define CMD_SHOOTER_STATUS_TRANS 0x0402
typedef struct __attribute__((packed)) {
	uint16_t heat;
	uint16_t bullet_allowance;
	float initial_speed;
} shooter_status_trans_t;

#define CMD_ROBOT_STATUS_UPPER_TRANS 0x0403
typedef struct __attribute__((packed)) {
	uint8_t controller_online;
} robot_status_upper_trans_t;

#define CMD_ROBOT_STATUS_JUDGE_TRANS 0x0404
typedef struct __attribute__((packed)) {
	uint8_t robot_id;
	uint16_t shooter_barrel_cooling_value;
	uint16_t shooter_barrel_heat_limit;
} robot_status_judge_trans_t;

/*=========================================End of Users' Data TypeDef   ========================================= */


void board_comm_init(void);
void board_comm_task(void *args);

#endif

