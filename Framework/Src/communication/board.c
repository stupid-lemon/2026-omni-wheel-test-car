#include "communication/board.h"

#include "communication_internal.h"

#include "debug/panic.h"

static void validateRx(const communication_t *link, uint16_t command) {
  if ((command ^ link->config.can.receiveId) & link->config.can.receiveMask)
    debug_panic("board Rx outside CAN subscription");
}

const communication_protocol_t communication_board_protocol = {
    .payloadCapacity = 8U,
    .commandMax = CAN_SFF_MASK,
    .create = communication_canCreate,
    .validateRx = validateRx,
    .receive = communication_canReceive,
    .send = communication_canSend,
};
