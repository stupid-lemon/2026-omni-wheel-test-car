#ifndef PERFORMANCE_TEST_H_
#define PERFORMANCE_TEST_H_

#include "stdint.h"
#include "os.h"

typedef struct {
	uint32_t time_stamp;
	float pitch;
	float pitch_spd;
	float yaw;
	float yaw_spd;
} log_data_t;

typedef struct {
	uint32_t update_time;
	float p_pos_tar;
	float p_spd_tar;
	float y_pos_tar;
	float y_spd_tar;
} ref_data_t;

uint8_t performance_test_is_on(void);
void performance_test_start(void);
void performance_test_stop(void);
void performance_test_reset(void);

void performance_test_init(void);
void performance_test_task(void *args);

void performance_test_set_yaw_sine(float amplitude, float frequency, float offset);

extern ref_data_t cur_ref;

#endif

