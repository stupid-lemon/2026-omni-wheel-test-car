#ifndef _SHOOT_17MM_H
#define _SHOOT_17MM_H

#include "func_lib.h"
#include "robot_conf.h"
#include "os.h"
#include "comm.h"
#include "board_comm.h"
#include "controller_facade.h"

#define FRIC_L 0
#define FRIC_R 1

#define AUTO_INF 0

#define COUNTER_LEN 3

#define FRIC_DELTA_UP 	50
#define FRIC_DELTA_DOWN 200

typedef struct {
	uint8_t triggered;
	uint32_t trigger_ts;
	uint32_t shot_ts;
	uint32_t latency;
} observer_t;

typedef enum {
	SHOOTER_IDLE,
	SHOOTER_RUNNING,
} shooter_state_e;

typedef enum {
	HEAT_NORMAL,
	HEAT_COOLING,
} heat_state_e;

typedef enum {
	BLOCK_IDLE,
	BLOCK_STOP_FEEDER,
	BLOCK_REVERSE_FEEDER,
} block_state_e;


typedef struct {
	float last_fric_speed;
	float integral;
	uint8_t shot; 
	int16_t count;
} bullet_counter_t;

typedef struct {
	float q_shot;
	float r_cool;
	float H_cap;
	
  float alpha_pause;
  float beta_resume;
} heat_cfg_t;

typedef struct {
	heat_cfg_t cfg;
	float H_est;
	float last_update_time;	// s
	heat_state_e state;
} heat_t;

typedef struct {
	uint8_t enable;
	uint16_t block_time;
	uint16_t recovery_time;
	block_state_e state;
} block_t;

typedef struct {
	uint8_t fric_on;
	float bullet_speed;
	int16_t fric_speed_set[2];	// rpm, before deceleration
	int16_t fric_speed_get[2];	// rpm, before deceleration
	
	uint8_t feeder_on;
	float feeder_speed_set;		// deg/s, after deceleration
	float feeder_speed_get;		// deg/s, after deceleration
	
	bullet_counter_t bullet_counter;
	heat_t heat;
	block_t block;
} shoot_17mm_info_t;

typedef struct {
	uint8_t fric_on;
	int16_t speed;
	int16_t speed_set[2]; // rpm
	
	float bullet_speeds[COUNTER_LEN]; // m/s
	uint8_t cur_index;
	uint8_t cur_count;
	uint8_t freeze_shots;
} shoot_17mm_fric_t;

typedef struct {
	shooter_state_e state;
	uint16_t target_count;
	uint16_t shot_count;
	uint8_t feeder_on;
	float feeder_speed_set;	// deg/s, after deceleration
	uint8_t auto_mode;
} shoot_17mm_shooter_t;

typedef struct {
	shoot_17mm_fric_t fric;
	shoot_17mm_shooter_t shooter;
	shoot_17mm_info_t info;
} shoot_17mm_t;

void shoot_17mm_task(void *args);

void shoot_17mm_set_fric(uint8_t enable);
uint8_t shoot_17mm_set_shooter(uint16_t fire_count);

void shoot_17mm_stop_fric(void);
void shoot_17mm_stop_shooter(void);

#endif

