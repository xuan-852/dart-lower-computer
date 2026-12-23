#ifndef BSP_CAN_BUS_H
#define BSP_CAN_BUS_H

#include "fw_port.h"

/* Each counter has one writer. Mailbox submission does not imply ACK. */
typedef struct {
    uint32_t rx_frames, rx_rejected, rx_dropped, rx_expired, hal_errors;
    uint32_t tx_submitted, tx_dropped, abort_requests, tx_errors;
    uint32_t esr, bus_off_events;
    uint8_t tec, rec, bus_off;
} CanDiagnostics;
extern volatile CanDiagnostics can_diag;

bool can_bus_start(uint8_t node);
bool can_bus_read(CanFrame *frame, uint32_t now);
void can_bus_poll(uint32_t now);
uint8_t can_bus_faults(void);

#endif
