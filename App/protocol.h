#ifndef PROTOCOL_H
#define PROTOCOL_H
#include "fw_port.h"

typedef struct {
    uint8_t tec, rec, mhz;
    uint32_t bus_off_events;
    bool bus_off;
} Link;
void proto_init(uint32_t now);
void proto_receive(const CanFrame *frame, uint32_t now);
void proto_tick(const Inputs *in, const Link *link, uint32_t now);
const Profile *proto_profile(void);
const Outputs *proto_outputs(void);
bool proto_enabled(void);
#endif
