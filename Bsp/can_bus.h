#ifndef BSP_CAN_BUS_H
#define BSP_CAN_BUS_H

#include "fw_port.h"

bool can_bus_start(uint8_t node);
bool can_bus_read(CanFrame *frame, uint32_t now);
void can_bus_poll(uint32_t now);
uint8_t can_bus_faults(void);

#endif
