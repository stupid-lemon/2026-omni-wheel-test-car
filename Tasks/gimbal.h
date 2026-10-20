#ifndef _GIMBAL_H_
#define _GIMBAL_H_

#include "func_lib.h"
#include "robot_conf.h"
#include "os.h"
#include "comm.h"
#include "controller_facade.h"

typedef struct {
	float yaw_angle_set;
	float yaw_speed_set;
	
	float pitch_angle_set;
	float pitch_speed_set;
	
	uint8_t auto_mode;
} gimbal_command_t;

typedef struct {
	float yaw_angle_get;
	float yaw_speed_get;
	float pitch_angle_get;
	float pitch_speed_get;
	
	uint8_t auto_mode;
	uint8_t prev_mode;
	
	uint16_t yaw_motor_angle_get;
	float yaw_upper_bound;
	float yaw_lower_bound;
	
	float pitch_upper_bound;
	float pitch_lower_bound;
} gimbal_info_t;

typedef struct {
	gimbal_command_t command;
	gimbal_info_t info;
} gimbal_t;

extern gimbal_t gimbal;

void gimbal_task(void *args);

void gimbal_set_command(gimbal_command_t *gimbal_cmd);

#endif
