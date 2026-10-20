#ifndef USB_COMM_H_
#define USB_COMM_H_

#include "usb_communicate.h"
#include "os.h"

#define CMD_USB_DEMO1 0x0283
typedef struct __attribute__((packed)) {
	float yaw;
	float pitch;
	float roll;
} usb_demo1_t;

#define CMD_USB_DEMO2 0x0765
typedef struct __attribute__((packed)) {
	float time_stamp;
} usb_demo2_t;

void usb_comm_init(void);
void usb_comm_task(void *args);

#endif

