#ifndef DART_DOWN_FIRMWARE_H
#define DART_DOWN_FIRMWARE_H

#include <stdint.h>

typedef struct {
    uint32_t samples, di_edges[5], rx_301, last_301_ms;
    uint8_t di_active, levels, can_started, enabled, last_seq;
} BenchState;

extern volatile BenchState bench;

void firmware_init(void);
void firmware_poll(void);

#endif
