#ifndef BSP_IO_H
#define BSP_IO_H
#include "fw_port.h"
void io_init(void);
bool io_configure(const Profile *profile);
void io_read(Inputs *in);
void io_apply(const Profile *profile, const Outputs *out);
void io_serial_poll(bool enabled, bool want_rx, uint32_t now);
#endif
