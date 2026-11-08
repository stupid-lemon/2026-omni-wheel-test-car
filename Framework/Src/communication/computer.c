#include "communication/computer.h"

#include "communication_internal.h"

static void create(communication_t *link) { communication_uartCreate(link, 0xA0U); }

const communication_protocol_t communication_computer_protocol = {
    .payloadCapacity = COMMUNICATION_PAYLOAD_MAX_SIZE,
    .commandMax = UINT16_MAX,
    .create = create,
    .receive = communication_uartReceive,
    .send = communication_uartSend,
};
