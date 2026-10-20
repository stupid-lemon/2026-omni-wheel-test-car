#ifndef _CHASSIS_H_
#define _CHASSIS_H_

#include "func_lib.h"
#include "robot_conf.h"

typedef enum {
	FOLLOW_ON_0_DEGREE = 1,
	FOLLOW_ON_180_DEGREE = 2,
	FOLLOW_OFF = 0,
} chassis_follow_t;

typedef struct {
	float vx_set;
	float vy_set;
	float vw_set;
	chassis_follow_t follow;
} chassis_command_t;

void chassis_task(void *args);

#endif

