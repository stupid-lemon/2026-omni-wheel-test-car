/*	How to use?
		1. you can only use function in Interface section
		2. you can see enum or struct of argument in gimbal.h
		3. you can modify macro define about shoot in robot_conf.h
	*/

#include "gimbal.h"

gimbal_t gimbal;

PVI pvi_yaw, pvi_pitch;
Controller ctrl_yaw, ctrl_pitch;

IMUProvCtx yaw_ctx, pitch_ctx;
MeasProvider yaw_prov, pitch_prov;

PVIParams yaw_manual_params, pitch_manual_params;
PVIParams yaw_auto_params, pitch_auto_params;

// ****************************************** Begin of Init ******************************************//

void gimbal_init(void) {
	gimbal_info_t *info = &gimbal.info;
	gimbal_command_t *cmd = &gimbal.command;
	
	cmd->yaw_angle_set = 0.f;
	cmd->yaw_speed_set = 0.f;
	cmd->pitch_angle_set = 0.f;
	cmd->pitch_speed_set = 0.f;
	
	info->yaw_angle_get = 0.f;
	info->yaw_speed_get = 0.f;
	info->pitch_angle_get = 0.f;
	info->pitch_speed_get = 0.f;
	
	info->auto_mode = 0;
	info->prev_mode = 0;
	
	// set pvi parameters
	yaw_manual_params   = (PVIParams){.Kp=1500.0f, .Kv= 6500.0f, .Ki= 0.0f, .out_limit=15000.0f, .integral_limit=4000.0f};
	pitch_manual_params = (PVIParams){.Kp=2000.0f, .Kv= 5000.0f, .Ki=40.0f, .out_limit=15000.0f, .integral_limit=4000.0f};

	yaw_auto_params   = (PVIParams){.Kp=1200.0f, .Kv= 4000.0f, .Ki= 0.0f, .out_limit=15000.0f, .integral_limit=5000.0f};
	pitch_auto_params = (PVIParams){.Kp=1500.0f, .Kv= 4000.0f, .Ki= 80.0f, .out_limit=15000.0f, .integral_limit=4000.0f};
	
	// init pvi controller
	pvi_init(&pvi_yaw,   yaw_manual_params,   CTRL_TS,  1.0f);
	pvi_init(&pvi_pitch, pitch_manual_params, CTRL_TS, -1.0f);

	// init meas provider
	imu_ctx_init(&yaw_ctx,   IMU_AXIS_YAW,   1.0f, 1.0f);
	imu_ctx_init(&pitch_ctx, IMU_AXIS_PITCH, 1.0f, 1.0f);
	
	yaw_prov   = make_imu_provider(&yaw_ctx);
	pitch_prov = make_imu_provider(&pitch_ctx);
	
	// bind meas to pvi controller
	pvi_bind_provider(&pvi_yaw,   &yaw_prov,   1);
	pvi_bind_provider(&pvi_pitch, &pitch_prov, 1);
	
	// make controller instance
	ctrl_yaw   = make_pvi(&pvi_yaw);
	ctrl_pitch = make_pvi(&pvi_pitch);
	
	controller_enable(&ctrl_yaw,   true);
	controller_enable(&ctrl_pitch, true);
	
	// bind controller to runtime
	control_runtime_bindi16(&ctrl_yaw,   &CAN2_MotorCurrents[YAW_ID],   15000.0f);
	control_runtime_bindi16(&ctrl_pitch, &CAN1_MotorCurrents[PITCH_ID], 15000.0f);
}

// ****************************************** End of Init ******************************************//

// **************************************** Begin of Interface Function *****************************************//

void gimbal_set_command(gimbal_command_t *gimbal_cmd) {
	gimbal_info_t *info = &gimbal.info;
	gimbal_command_t *cmd = &gimbal.command;
	
	cmd->yaw_angle_set = gimbal_cmd->yaw_angle_set;
	cmd->yaw_speed_set = gimbal_cmd->yaw_speed_set;
	cmd->pitch_angle_set = gimbal_cmd->pitch_angle_set;
	cmd->pitch_speed_set = gimbal_cmd->pitch_speed_set;
	
	cmd->auto_mode = gimbal_cmd->auto_mode;

	VAL_LIMIT(cmd->pitch_angle_set, info->pitch_lower_bound, info->pitch_upper_bound);
	
	controller_set_pvref(&ctrl_yaw,   cmd->yaw_angle_set,   cmd->yaw_speed_set);
	controller_set_pvref(&ctrl_pitch, cmd->pitch_angle_set, cmd->pitch_speed_set);
	
	#if LIMIT_YAW
	VAL_LIMIT(gimbal.command.yaw_angle_set, gimbal.info.yaw_lower_bound, gimbal.info.yaw_upper_bound);
	#endif
}

// **************************************** End of Interface Function *****************************************//

// **************************************** Begin of Helper Function ****************************************//

void gimbal_info_update(void) {
	gimbal_info_t *info = &gimbal.info;
	
	float yaw, pitch, roll;
	float yaw_speed, pitch_speed, roll_speed;
	get_std_angle(&yaw, &pitch, &roll, &yaw_speed, &pitch_speed, &roll_speed);
	
	info->yaw_angle_get = yaw;
	info->yaw_speed_get = yaw_speed;
	info->pitch_angle_get = pitch;
	info->pitch_speed_get = pitch_speed;
	
	info->auto_mode = gimbal.command.auto_mode;
	
	info->yaw_motor_angle_get = CAN2_Motors[YAW_ID].angle;
	
	#if LIMIT_YAW
	info->yaw_upper_bound = yaw + (info->yaw_motor_angle_get - YAW_MOTOR_LOWER_BOUND)/DEGREE_TO_MOTOR;
	info->yaw_lower_bound = yaw + (info->yaw_motor_angle_get - YAW_MOTOR_UPPER_BOUND)/DEGREE_TO_MOTOR;
	#endif
	
	info->pitch_lower_bound = PITCH_IMU_LOWER_BOUND;
	info->pitch_upper_bound = PITCH_IMU_UPPER_BOUND;
	
	if (info->prev_mode != info->auto_mode) {
		if (info->auto_mode) {
			pvi_set_params(&pvi_yaw,   yaw_auto_params,   1);
			pvi_set_params(&pvi_pitch, pitch_auto_params, 1);
		} else {
			pvi_set_params(&pvi_yaw,   yaw_manual_params,   1);
			pvi_set_params(&pvi_pitch, pitch_manual_params, 1);
		}
	}
	info->prev_mode = info->auto_mode;
}

// **************************************** End of Helper Function ****************************************//

void gimbal_task(void *args) {
	gimbal_init();

	while(1) {
		gimbal_info_update();
		delay(5);
	}
}

