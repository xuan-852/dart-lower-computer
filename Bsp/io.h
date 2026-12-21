#ifndef BSP_IO_H
#define BSP_IO_H

#include "fw_port.h"

/* All entry points run in the foreground, after the CubeMX initializers. */
void io_init(void);
void io_read(BoardInputs *in); /* Sample once per millisecond. */
void io_apply(const BoardOutputs *out);
void io_serial_poll(bool enabled, bool subscribed, uint32_t now);

#endif
