#include "usb_comm.h"
#include "imu.h"

uint8_t usb_comm_online;

usb_demo1_t demo1;
usb_demo2_t demo2;

void usb_demo1_packer(uint8_t *buffer) {
	demo1.yaw   = attitude.yaw;
	demo1.pitch = attitude.pitch;
	demo1.roll  = attitude.roll;
	memcpy(buffer, &demo1, sizeof(usb_demo1_t));
}

void usb_demo2_handler(uint8_t *data) {
	memcpy(&demo2, data, sizeof(usb_demo2_t));
	usb_comm_online = 200;
}

void usb_comm_init(void) {
	usb_comm_online = 0;
	usb_communicate_init();
	
	// register packers
	usb_packer_register(CMD_USB_DEMO1, sizeof(usb_demo1_t), usb_demo1_packer);
	
	// register handlers
	usb_handler_register(CMD_USB_DEMO2, usb_demo2_handler);
	
	osThreadCreate("usb_comm_task", usb_comm_task, NULL, osPriorityNormal, 128);
}

void usb_comm_task(void *args) {
	while (1) {
		if (usb_comm_online) {
			usb_comm_online --;
		}
		
		usb_send();
		delay(10);
	}
}
