#include "can_driver.h"

// TODO: TX path currently relies on polling (can_tx_pump) to avoid stalls when TX IRQ/callback handling is not guaranteed.
// Proper solution: enable CANx TX/SCE interrupts in MX-generated MSP and keep ISR logic HAL-only.

extern CAN_HandleTypeDef hcan1, hcan2;

can_tx_queue_t can1_tx_queue;
can_tx_queue_t can2_tx_queue;

can_tx_status_t can_tx_enqueue(CAN_HandleTypeDef *hcan, uint32_t std_id, uint8_t dlc, uint8_t buf[8]);
can_tx_status_t can_tx_dequeue(CAN_HandleTypeDef *hcan);

void CAN_Driver_Init(void) {
	CAN_FilterTypeDef filter;

	filter.FilterIdHigh = ESC_BASE_ID << 5;
	filter.FilterIdLow = CAN_ID_STD << 2 | CAN_RTR_DATA << 1;
	filter.FilterMaskIdHigh = 0x0000;
	filter.FilterMaskIdLow = 0x0000;
	filter.FilterFIFOAssignment = CAN_FilterFIFO0;
	filter.FilterMode = CAN_FILTERMODE_IDMASK;
	filter.FilterScale = CAN_FILTERSCALE_32BIT;
	filter.FilterActivation = CAN_FILTER_ENABLE;
	filter.SlaveStartFilterBank = CAN2_FILTER_START_BANK;
	/* config the filter on CAN1 */
	filter.FilterBank = 0;
	HAL_CAN_ConfigFilter(&hcan1, &filter);
	/* config the filter on CAN2 */
	filter.FilterBank = CAN2_FILTER_START_BANK;
	HAL_CAN_ConfigFilter(&hcan2, &filter);
	HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
	HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
	HAL_CAN_Start(&hcan1);
	HAL_CAN_Start(&hcan2);
		
	can1_tx_queue.hcan = &hcan1;
	can1_tx_queue.head = 0;
	can1_tx_queue.tail = 0;
	can1_tx_queue.overflow_count = 0;
	can1_tx_queue.error_count = 0;
	
	can2_tx_queue.hcan = &hcan2;
	can2_tx_queue.head = 0;
	can2_tx_queue.tail = 0;
	can2_tx_queue.overflow_count = 0;
	can2_tx_queue.error_count = 0;
	
	HAL_CAN_ActivateNotification(&hcan1, CAN_IT_TX_MAILBOX_EMPTY);
	HAL_CAN_ActivateNotification(&hcan2, CAN_IT_TX_MAILBOX_EMPTY);

	/*
	 * TODO: (MX / platform)
	 * Ensure CANx_TX_IRQn (and ideally CANx_SCE_IRQn) are enabled in NVIC and
	 * CANx_TX_IRQHandler/CANx_SCE_IRQHandler call HAL_CAN_IRQHandler(&hcanx).
	 * Otherwise TX-complete callbacks may be missed or become timing-dependent
	 * (e.g., only processed when RX IRQ happens to call HAL_CAN_IRQHandler).
	 */
}

static inline uint8_t can_tx_queue_full(can_tx_queue_t *queue) {
	return ((queue->tail + 1) % CAN_TX_QUEUE_SIZE) == queue->head;
}

static inline uint8_t can_tx_queue_empty(can_tx_queue_t *queue) {
	return queue->head == queue->tail;
}

static inline can_tx_queue_t* can_get_queue(CAN_HandleTypeDef *hcan) {
	if (hcan == &hcan1) return &can1_tx_queue;
	if (hcan == &hcan2) return &can2_tx_queue;
	else return NULL;
}

static inline void can_tx_pump(CAN_HandleTypeDef *hcan) {
	can_tx_queue_t *queue = can_get_queue(hcan);
	if (queue == NULL) return;
	
	while (!can_tx_queue_empty(queue) && HAL_CAN_GetTxMailboxesFreeLevel(hcan) > 0) {
		if (can_tx_dequeue(hcan) != CAN_TX_OK) break;
	}
}

can_tx_status_t can_tx_enqueue(CAN_HandleTypeDef *hcan, uint32_t std_id, uint8_t dlc, uint8_t buf[8]) {
	can_tx_queue_t *queue = can_get_queue(hcan);
	if (queue == NULL) return CAN_TX_ERROR;
	
	if (can_tx_queue_full(queue)) {
		queue->overflow_count++;
		return CAN_TX_QUEUE_FULL;
	}
	
	queue->msgs[queue->tail].std_id = std_id;
	queue->msgs[queue->tail].dlc = dlc;
	memcpy(queue->msgs[queue->tail].buf, buf, dlc);
	queue->tail = (queue->tail + 1) % CAN_TX_QUEUE_SIZE;
	
	return CAN_TX_OK;
}

can_tx_status_t can_tx_dequeue(CAN_HandleTypeDef *hcan) {
	uint32_t mailbox;
	can_tx_queue_t *queue = can_get_queue(hcan);
	if (queue == NULL) return CAN_TX_ERROR;
	
	if (can_tx_queue_empty(queue)) return CAN_TX_QUEUE_EMPTY;
	
	can_tx_msg_t *msg = &queue->msgs[queue->head];

	CAN_TxHeaderTypeDef header = {
		.StdId = msg->std_id, .IDE = CAN_ID_STD,
		.RTR = CAN_RTR_DATA, .DLC = msg->dlc
	};
	
	HAL_StatusTypeDef status = HAL_CAN_AddTxMessage(queue->hcan, &header, msg->buf, &mailbox);
	if (status != HAL_OK) {
		queue->error_count++;
		return CAN_TX_ERROR;
	}

	queue->head = (queue->head + 1) % CAN_TX_QUEUE_SIZE;
	return CAN_TX_OK;
}

can_tx_status_t CAN_Driver_Send(CAN_HandleTypeDef *hcan, uint32_t std_id, uint8_t dlc, uint8_t buf[8]) {
	can_tx_queue_t *queue = can_get_queue(hcan);
	if (queue == NULL) return CAN_TX_ERROR;
	if (dlc > 8) return CAN_TX_ERROR;

	// Flush backlog first (keeps FIFO order enven if TX callbacks are missed)
	can_tx_pump(hcan);

	// Always enqueue to preserve message order
	can_tx_status_t status = can_tx_enqueue(hcan, std_id, dlc, buf);
	if (status != CAN_TX_OK) return status;

	// Flush again so a one-shot send doesn't wait in the queue for next Send/callback
	can_tx_pump(hcan);

	return CAN_TX_OK;
}

/*
 * TODO: Consider calling can_tx_pump(hcan) instead of single dequeue.
 * Pumping improves throughput (fill all free mailboxes) and is robust if one TX event is coalesced.
 */
void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan) { can_tx_dequeue(hcan); }
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan) { can_tx_dequeue(hcan); }
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan) { can_tx_dequeue(hcan); }
