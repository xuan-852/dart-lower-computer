#ifndef FIRMWARE_H
#define FIRMWARE_H
#include <stdint.h>
typedef struct {
    uint32_t samples, received;
    uint16_t raw, drive;
    uint8_t version, enabled, can_started;
} BenchState;
extern volatile BenchState bench;
void firmware_init(void);
void firmware_poll(void);
#endif
