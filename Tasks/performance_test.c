#include "performance_test.h"
#include "comm.h"
#include <math.h>

// Reference data
//#include "data/log_reference_data.h"

#ifndef LOG_REFERENCE_DATA_H
const static log_data_t logs[1] = {
	{0, 0.0f, 0.0f, 0.0f, 0.0f},
};
const static int log_count = 1;
#endif

ref_data_t cur_ref;
uint8_t start_flag = 0;
uint32_t log_idx = 0;

// Yaw sine wave parameters
static float yaw_amplitude = 0.0f;
static float yaw_frequency = 0.0f;
static float yaw_offset = 0.0f;
static uint8_t use_sine = 0;

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

void performance_test_set_yaw_sine(float amplitude, float frequency, float offset) {
	yaw_amplitude = amplitude;
	yaw_frequency = frequency;
	yaw_offset = offset;
	use_sine = 1;
}

void performance_test_init(void) {
	log_idx = 0;
	use_sine = 0;
	
	osThreadCreate("performance_test_task", performance_test_task, NULL, osPriorityNormal, 128);
}

void performance_test_once(void) {
	log_idx = 0;
	delay(500);
	
	uint32_t start_time = time();
	
	while (start_flag) {
		uint32_t elapsed_ms = time() - start_time;
		
		if (use_sine) {
			// Sine wave mode: generate yaw sine reference
			float elapsed_s = (float)elapsed_ms / 1000.0f;
			float phase = 2.0f * M_PI * yaw_frequency * elapsed_s;
			
			// Position: A*sin(2πft) + offset
			float yaw_target = yaw_amplitude * sinf(phase) + yaw_offset;
			
			// Velocity: derivative = A*2πf*cos(2πft) [deg/s -> rad/s]
			float yaw_velocity = yaw_amplitude * 2.0f * M_PI * yaw_frequency * cosf(phase) * DEGREE_TO_RAD;
			
			cur_ref.update_time = time();
			cur_ref.p_pos_tar = 0.0f;           // Pitch hold at 0
			cur_ref.p_spd_tar = 0.0f;
			cur_ref.y_pos_tar = yaw_target;     // Yaw position [deg]
			cur_ref.y_spd_tar = yaw_velocity;   // Yaw velocity [rad/s]
		} else {
			// Log replay mode: play back recorded data
			if (log_idx < log_count && elapsed_ms >= logs[log_idx].time_stamp) {
				const log_data_t *cur_log = &logs[log_idx];
				
				cur_ref.update_time = time();
				cur_ref.p_pos_tar = cur_log->pitch;
				cur_ref.p_spd_tar = cur_log->pitch_spd;
				cur_ref.y_pos_tar = cur_log->yaw;
				cur_ref.y_spd_tar = cur_log->yaw_spd;
				
				log_idx ++;
			}
			
			// Stop when log replay finishes
			if (log_idx >= log_count) {
				start_flag = 0;
				break;
			}
		}
		
		delay(1);
		
		// Check stop flag again after delay for immediate response
		if (!start_flag) {
			break;
		}
	}
}

uint8_t performance_test_is_on(void) { return start_flag; }

void performance_test_start(void) { start_flag = 1; }

void performance_test_stop(void) { start_flag = 0; }

void performance_test_reset(void) {
	start_flag = 0;
	log_idx = 0;
	use_sine = 0;
	yaw_amplitude = 0.0f;
	yaw_frequency = 0.0f;
	yaw_offset = 0.0f;
}

void performance_test_task(void *args) {
	while (1) {
		if (start_flag) {
			performance_test_once();
			start_flag = 0;
		}
		delay(5);
	}
}
