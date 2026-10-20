/*	How to use?
		If you want to send message:
		1. add a struct typedef and header in board_comm.h
		2. define a function in Packer section
		3. register the packer with header and priority in board_comm_init()
		
		If you want to receive message:
		1. add a struct typedef and header in board_transmit.h
		2. define a variable in Data section
		3. define a function in Handler section
		4. register the handler with header in board_transmit_init()
		5. if you want a global variable for all files, declare extern in board_comm.h
		
		If the sent and received data is the same, then the header (command id) and struct define should be the same
		
		If you are confused with how to write a packer and handler, hope the demo_trans will help you understand
	*/

#include "board_comm.h"

uint32_t board_comm_online;

/*================================Begin of Data ===========================================================*/
demo_trans_t demo_trans;
measure_data_trans_t measure_data_trans;
chassis_cmd_trans_t chassis_cmd_trans;
shooter_status_trans_t shooter_status_trans;
robot_status_upper_trans_t robot_status_upper_trans;
robot_status_judge_trans_t robot_status_judge_trans;

/*================================End of Data=============================================================*/

/*================================Begin of Packer Define =================================================*/
void demo_packer(uint8_t buf[8]) {
	demo_trans.pitch = attitude.pitch;
	demo_trans.yaw = attitude.yaw;
	memcpy(buf, &demo_trans, sizeof(demo_trans_t));
}

void chassis_cmd_packer(uint8_t buf[8]) {
	memcpy(buf, &chassis_cmd_trans, sizeof(chassis_cmd_trans_t));
}

void robot_status_upper_packer(uint8_t buf[8]) {
	robot_status_upper_trans.controller_online = manual_online;
	memcpy(buf, &robot_status_upper_trans, sizeof(robot_status_upper_trans_t));
}

/*================================End of Packer Define =================================================*/

/*================================Begin of Handler Define =================================================*/
void demo_handler(uint8_t *data) {
	memcpy(&demo_trans, data, sizeof(demo_trans_t));
	board_comm_online = 200;
}

float ref_yaw_spd, ref_mtr_spd;
float last_mtr_spd;
void measure_data_handler(uint8_t* data) {
	memcpy(&measure_data_trans, data, sizeof(measure_data_trans_t));
	ref_yaw_spd = measure_data_trans.gyroYaw / DEGREE_TO_RAD;
	ref_mtr_spd = last_mtr_spd + 0.05f * ((float)(measure_data_trans.motorSpeed) * 6.0f - last_mtr_spd);
	last_mtr_spd = ref_mtr_spd;
	board_comm_online = 200;
}

void shooter_status_handler(uint8_t *data) {
	memcpy(&shooter_status_trans, data, sizeof(shooter_status_trans_t));
	board_comm_online = 200;
}

void robot_status_judge_handler(uint8_t *data) {
	memcpy(&robot_status_judge_trans, data, sizeof(robot_status_judge_trans_t));
	board_comm_online = 200;
}

/*================================End of Handler Define====================================================*/

void board_comm_init(void) {
	board_comm_online = 0;
	board_communicate_init();
	
	// ==== register packer ====
	//comm_packer_register(CMD_DEMO_TRANS, demo_packer, PRIO_NORM);
	comm_packer_register(CMD_CHASSIS_CMD_TRANS, chassis_cmd_packer, PRIO_HIGH);
	comm_packer_register(CMD_ROBOT_STATUS_UPPER_TRANS, robot_status_upper_packer, PRIO_LOW);
	
	// ==== register handler ====
	//comm_handler_register(CMD_DEMO_TRANS, demo_handler);
	comm_handler_register(CMD_MEASURE_DATA_TRANS, measure_data_handler);
	comm_handler_register(CMD_SHOOTER_STATUS_TRANS, shooter_status_handler);
	comm_handler_register(CMD_ROBOT_STATUS_JUDGE_TRANS, robot_status_judge_handler);
	
	osThreadCreate("board_transmit_task", board_comm_task, NULL, osPriorityNormal, 128);
}

void board_comm_task(void *args) {
	while (1) {
		if(board_comm_online) {
			board_comm_online --;
		}
		
		comm_sender();
		delay(1);
	}
}
