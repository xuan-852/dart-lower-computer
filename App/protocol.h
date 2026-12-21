#ifndef DART_DOWN_PROTOCOL_H
#define DART_DOWN_PROTOCOL_H

#include "fw_port.h"

/* Single foreground owner. All timestamps use the same wrapping 1 ms clock.
 * Only standard, non-RTR, DLC=8 data frames may enter proto_receive(). */
void proto_init(uint8_t node, uint8_t po_mask, uint32_t now);
void proto_receive(const CanFrame *frame, uint32_t now);
void proto_tick(const BoardInputs *in, uint32_t now);

/* The requested outputs differ from the currently latched timer outputs.
 * The latter must be reported by the board in BoardInputs.pwm_us. */
const BoardOutputs *proto_outputs(void);
bool proto_enabled(void);
bool proto_uart_subscribed(void);

#endif
