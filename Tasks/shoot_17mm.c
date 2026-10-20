#include "shoot_17mm.h"

shoot_17mm_t shoot_17mm;
extern shooter_status_trans_t shooter_status_trans;
extern robot_status_judge_trans_t robot_status_judge_trans;

observer_t obs;

PIDParams fric_l_params, fric_r_params, feeder_params;

PID pid_fric_l, pid_fric_r, pid_feeder;
static Controller ctrl_fric_l, ctrl_fric_r, ctrl_feeder;

static DJIMotorProvCtx fric_l_ctx, fric_r_ctx, feeder_ctx;
static MeasProvider fric_l_prov, fric_r_prov, feeder_prov;

static inline int16_t clampi16(int16_t x, int16_t lo, int16_t hi) {
	return x < lo ? lo : (x > hi ? hi : x);
}

void shoot_17mm_init(void) {
	shoot_17mm.shooter.state = SHOOTER_IDLE;
	shoot_17mm.info.heat.state = HEAT_COOLING;
	shoot_17mm.info.heat.cfg = (heat_cfg_t){
		.q_shot = HEAT_PER_SHOOT, .r_cool = 10, .H_cap = 200,
		.alpha_pause = HEAT_UPPER_FACTER, .beta_resume = HEAT_LOWER_FACTOR,
	};
	shoot_17mm.info.block.state = BLOCK_IDLE;
	
	// set pid parameters
	fric_l_params = (PIDParams){.Kp=17.0f,  .Ki=400.0f, .Kd=0.0f, .out_limit=14000.0f, .integral_limit=4000.0f};
	fric_r_params = (PIDParams){.Kp=17.0f,  .Ki=400.0f, .Kd=0.0f, .out_limit=14000.0f, .integral_limit=4000.0f};
	feeder_params = (PIDParams){.Kp=210.0f, .Ki=1.5f,   .Kd=0.1f, .out_limit=10000.0f, .integral_limit=2500.0f};
	
	// init pid controller
	pid_init(&pid_fric_l, fric_l_params, CTRL_TS, PID_PLANT_VELOCITY);
	pid_init(&pid_fric_r, fric_r_params, CTRL_TS, PID_PLANT_VELOCITY);
	pid_init(&pid_feeder, feeder_params, CTRL_TS, PID_PLANT_VELOCITY);
	
	// init meas provider
	djimotor_ctx_init(&fric_l_ctx, &CAN1_Motors[FRIC_L_ID], 1.0f, 0.0f, 1, 0);
	djimotor_ctx_init(&fric_r_ctx, &CAN1_Motors[FRIC_R_ID], 1.0f, 0.0f, 1, 0);
	djimotor_ctx_init(&feeder_ctx, &CAN2_Motors[FEEDER_ID], (1.0f/M2006_REDUCTION_RATIO), 0.0f, 1, 0);
	
	fric_l_prov = make_djimotor_provider(&fric_l_ctx);
	fric_r_prov = make_djimotor_provider(&fric_r_ctx);
	feeder_prov = make_djimotor_provider(&feeder_ctx);
	
	// bind meas to pid controller
	pid_bind_provider(&pid_fric_l, &fric_l_prov, 1);
	pid_bind_provider(&pid_fric_r, &fric_r_prov, 1);
	pid_bind_provider(&pid_feeder, &feeder_prov, 1);
	
	// make controller instance
	ctrl_fric_l = make_pid(&pid_fric_l);
	ctrl_fric_r = make_pid(&pid_fric_r);
	ctrl_feeder = make_pid(&pid_feeder);
	
	controller_enable(&ctrl_fric_l, true);
	controller_enable(&ctrl_fric_r, true);
	controller_enable(&ctrl_feeder, true);
	
	// bind controller to runtime
	control_runtime_bindi16(&ctrl_fric_l, &CAN1_MotorCurrents[FRIC_L_ID], 14000.0f);
	control_runtime_bindi16(&ctrl_fric_r, &CAN1_MotorCurrents[FRIC_R_ID], 14000.0f);
	control_runtime_bindi16(&ctrl_feeder, &CAN2_MotorCurrents[FEEDER_ID], 10000.0f);
	
	
	shoot_17mm.fric.speed = FRIC_SPD_25;
}

void shoot_17mm_set_fric(uint8_t enable) {
	shoot_17mm_fric_t *fric = &shoot_17mm.fric;
	
	fric->fric_on = enable;
	if(fric->fric_on) {
		controller_enable(&ctrl_fric_l, true);
		controller_enable(&ctrl_fric_r, true);
	}
}

void shoot_17mm_stop_fric(void) {
	shoot_17mm_set_fric(0);
}

uint8_t shoot_17mm_set_shooter(uint16_t fire_count) {
	shoot_17mm_shooter_t *shooter = &shoot_17mm.shooter;
	
	if(shooter->state == SHOOTER_RUNNING) return 0;
	*shooter = (shoot_17mm_shooter_t){
		.state = SHOOTER_RUNNING,
		.target_count = fire_count, .shot_count = 0,
		.feeder_on = 0, .feeder_speed_set = 0.f,
		.auto_mode = (fire_count == AUTO_INF),
	};
	return 1;
}

void shoot_17mm_stop_shooter(void) {
	shoot_17mm_shooter_t *shooter = &shoot_17mm.shooter;
	
	shooter->feeder_speed_set = 0.f;
	shooter->feeder_on = 0;
	shooter->state = SHOOTER_IDLE;
}

//

static inline float avg_abs(int16_t a, int16_t b) {
    return 0.5f * (float)( (a >= 0 ? a : -a) + (b >= 0 ? b : -b) );
}

static inline uint8_t is_fric_ready(void) {
	shoot_17mm_info_t *info = &shoot_17mm.info;
	float target_speed = avg_abs(info->fric_speed_set[FRIC_L], info->fric_speed_set[FRIC_R]);
	float cur_speed = avg_abs(info->fric_speed_get[FRIC_L], info->fric_speed_get[FRIC_R]);
	
	if(!info->fric_on || target_speed <= 1e-3f) return 0;
	return cur_speed > FRIC_READY_FACTOR * target_speed;
}

uint8_t update_count_bullet(void) {
	shoot_17mm_info_t *info = &shoot_17mm.info;
	bullet_counter_t *bc = &shoot_17mm.info.bullet_counter;
	
	bc->shot = 0;
	
	if(!is_fric_ready()) return 0;

	float target_speed = avg_abs(info->fric_speed_set[FRIC_L], info->fric_speed_set[FRIC_R]);
	float cur_speed = avg_abs(info->fric_speed_get[FRIC_L], info->fric_speed_get[FRIC_R]);

	if(cur_speed > FRIC_READY_FACTOR * target_speed) {
		float last_speed  = bc->last_fric_speed;
		float diff = cur_speed - last_speed;

		if(diff < DIFF_THRESHOLD) {
			bc->integral += diff;
		}
		else {
			uint8_t deep_enough = (bc->integral < FRIC_INTEGRAL_THRESHOLD);
			uint8_t drop_enough = (last_speed < (target_speed - FRIC_DROP_THRESHOLD));

			if(deep_enough && drop_enough) {
				bc->count += 1;
				bc->shot = 1;
				
				if (obs.triggered) {
					obs.triggered = 0;
					obs.shot_ts = time();
					obs.latency = obs.shot_ts - obs.trigger_ts;
				}
			}
			bc->integral = 0.0f;
		}
	}
	else bc->integral = 0.0f;

	bc->last_fric_speed = cur_speed;
	return bc->shot;
}

void update_heat(void) {
	heat_t *heat = &shoot_17mm.info.heat;
	heat_cfg_t *cfg = &shoot_17mm.info.heat.cfg;
	bullet_counter_t *bc = &shoot_17mm.info.bullet_counter;
	
	float cur_time = time() / 1000.f;
	float cooling_heat = heat->H_est - cfg->r_cool * (cur_time - heat->last_update_time);
	heat->H_est = (cooling_heat > 0.f ? cooling_heat : 0.f) + bc->shot * cfg->q_shot;
	heat->last_update_time = cur_time;
	
	float H_pause  = cfg->H_cap * cfg->alpha_pause;
	float H_resume = cfg->H_cap * cfg->beta_resume;
	
	switch (heat->state) {
		case HEAT_NORMAL:
			if(heat->H_est > H_pause) heat->state = HEAT_COOLING;
			break;
		case HEAT_COOLING:
			if(heat->H_est < H_resume) heat->state = HEAT_NORMAL;
			break;
		default:
			heat->state = HEAT_COOLING;
			break;
	}
}

void update_block(void) {
	shoot_17mm_info_t *info = &shoot_17mm.info;
	shoot_17mm_shooter_t *shooter = &shoot_17mm.shooter;
	heat_t *heat = &shoot_17mm.info.heat;
	block_t *block = &shoot_17mm.info.block;
	
	if(shooter->state == SHOOTER_RUNNING && heat->state != HEAT_COOLING && is_fric_ready()) {
		float speed_set = info->feeder_speed_set;
		float speed_get = info->feeder_speed_get;
		
		if(speed_set > FEEDER_MIN_DETECT && speed_get < BLOCK_SPEED_RATIO * speed_set) block->block_time ++;
		else block->block_time = 0;
		
		if(!block->enable && block->block_time > BLOCK_TIME_THRESHOLD) {
			block->enable = 1;
			block->state = BLOCK_STOP_FEEDER;
			block->recovery_time = 0;
			
			shooter->feeder_speed_set = 0.f;
			shooter->feeder_on = 0;
		}
	}
	else block->block_time = 0;
	
	if(!block->enable) return ;
	
	if(heat->state == HEAT_COOLING || !is_fric_ready()) {
		shooter->feeder_speed_set = 0.f;
		shooter->feeder_on = 0;
		return ;
	}
	
	block->recovery_time ++;
	switch (block->state) {
		case BLOCK_STOP_FEEDER:
			shooter->feeder_speed_set = 0.f;
			shooter->feeder_on = 0;
			if(block->recovery_time > BLOCK_STOP_FEEDER_TIME) {
				block->state = BLOCK_REVERSE_FEEDER;
				block->recovery_time = 0;
			}
			break;
		case BLOCK_REVERSE_FEEDER:
			shooter->feeder_speed_set = -FEEDER_REVERSE_SPEED;
			shooter->feeder_on = 1;
			if(block->recovery_time > BLOCK_REVERSE_FEEDER_TIME) {
				block->state = BLOCK_IDLE;
				block->block_time = 0;
				block->recovery_time = 0;
				block->enable = 0;
				
				shooter->feeder_speed_set = FEEDER_FAST_SPEED;
				shooter->feeder_on = 1;
			}
			break;
		default:
			break;
	}
}

void update_shooter(void) {
	shoot_17mm_shooter_t *shooter = &shoot_17mm.shooter;
	bullet_counter_t *bc = &shoot_17mm.info.bullet_counter;
	heat_t *heat = &shoot_17mm.info.heat;
	block_t *block = &shoot_17mm.info.block;
	
	switch (shooter->state) {
		case SHOOTER_IDLE:
			if(shooter->feeder_on) {
				shooter->feeder_speed_set = 0.f;
				shooter->feeder_on = 0;
			}
			break;
		case SHOOTER_RUNNING:
			if(block->enable) break;
			
			if(!is_fric_ready() || heat->state == HEAT_COOLING){
				if(shooter->feeder_on) {
					shooter->feeder_speed_set = 0.f;
					shooter->feeder_on = 0;
				}
				break;
			}
			if(!shooter->feeder_on) {
				shooter->feeder_speed_set = FEEDER_FAST_SPEED;
				shooter->feeder_on = 1;
			}
			
			if(bc->shot) {
				shooter->shot_count ++;
				if(!shooter->auto_mode && shooter->shot_count >= shooter->target_count) {
					shooter->feeder_speed_set = 0.f;
					shooter->feeder_on = 0;
					shooter->state = SHOOTER_IDLE;
				}
			}
			break;
		default:
			shooter->feeder_speed_set = 0.f;
			shooter->feeder_on = 0;
			shooter->state = SHOOTER_IDLE;
			break;
	}
	
	controller_set_vref(&ctrl_feeder, shooter->feeder_speed_set);
}

void update_fric(void) {
	shoot_17mm_fric_t *fric = &shoot_17mm.fric;
	bullet_counter_t *bc = &shoot_17mm.info.bullet_counter;
	
	if (bc->shot) {
		// tmp hardcode
		if (shoot_17mm.info.bullet_speed > 24.4f) {
			fric->speed -= 2 * FRIC_DELTA_DOWN;
			fric->freeze_shots = 8;
		} else {
			if (fric->freeze_shots) fric->freeze_shots --;
		}
		
		fric->bullet_speeds[fric->cur_index] = shoot_17mm.info.bullet_speed;
		fric->cur_index = (fric->cur_index + 1) % COUNTER_LEN;
		if (fric->cur_count < COUNTER_LEN) fric->cur_count ++;
		
		if (fric->cur_count >= COUNTER_LEN) {
			float avg_speed = 0.0f;
			for (uint8_t i = 0; i < COUNTER_LEN; i++) {
				avg_speed += fric->bullet_speeds[i];
			}
			avg_speed /= (float)COUNTER_LEN;
		
			// tmp hardcode
			if (avg_speed > 23.6f) {
				fric->speed -= FRIC_DELTA_DOWN;
			} else if (avg_speed < 23.0f) {
				if (!fric->freeze_shots) fric->speed += FRIC_DELTA_UP;
			}
		}
	}
	
	// tmp hardcode
	fric->speed = clampi16(fric->speed, 6500, 7400);
	if (fric->fric_on) {
		fric->speed_set[FRIC_L] =  (FRIC_DIR * fric->speed);
		fric->speed_set[FRIC_R] = -(FRIC_DIR * fric->speed);
	} else {
		fric->speed_set[FRIC_L] = 0;
		fric->speed_set[FRIC_R] = 0;
	}
	
	controller_set_vref(&ctrl_fric_l, fric->speed_set[FRIC_L]);
	controller_set_vref(&ctrl_fric_r, fric->speed_set[FRIC_R]);
}

void shoot_17mm_info_update(void) {
	shoot_17mm_info_t *info = &shoot_17mm.info;
	shoot_17mm_fric_t *fric = &shoot_17mm.fric;
	shoot_17mm_shooter_t *shooter = &shoot_17mm.shooter;
	
	info->fric_on = shoot_17mm.fric.fric_on;
	info->bullet_speed = shooter_status_trans.initial_speed;
	
	info->fric_speed_set[FRIC_L] = fric->speed_set[FRIC_L];
	info->fric_speed_set[FRIC_R] = fric->speed_set[FRIC_R];
	info->fric_speed_get[FRIC_L] = CAN1_Motors[FRIC_L_ID].speed;
	info->fric_speed_get[FRIC_R] = CAN1_Motors[FRIC_R_ID].speed;

	info->feeder_on = shooter->feeder_on;
	info->feeder_speed_set = shooter->feeder_speed_set;
	info->feeder_speed_get = CAN2_Motors[FEEDER_ID].speed / M2006_REDUCTION_RATIO;
	
	float H_cap = robot_status_judge_trans.shooter_barrel_heat_limit;
	float r_cool = robot_status_judge_trans.shooter_barrel_cooling_value;
	if(H_cap > 0)  info->heat.cfg.H_cap  = H_cap;
	if(r_cool > 0) info->heat.cfg.r_cool = r_cool;
	
	update_count_bullet();
	update_heat();
	update_block();
	update_shooter();
	update_fric();
}


void shoot_17mm_task(void *args) {
	shoot_17mm_init();
	while (1) {
		shoot_17mm_info_update();
		delay(5);
	}
}
