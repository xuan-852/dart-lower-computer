#ifndef FW_PORT_H
#define FW_PORT_H

#include <stdbool.h>
#include <stdint.h>

/* Board_1 profile. Every node on the same bus needs a unique ID. */
#ifndef FW_NODE_ID
#define FW_NODE_ID 0U
#endif
#if FW_NODE_ID > 15U
#error "FW_NODE_ID must be 0..15"
#endif

#define FW_LOCK_US 2060U
/* Try X1 first. Override with 1 for oscillator-free bench tests. */
#ifndef FW_USE_HSI
#define FW_USE_HSI 0
#endif
/* PO1..3 remain high impedance pending hardware qualification. */
#define FW_PO_MASK 0U

typedef struct {
    uint16_t id;
    uint8_t data[8];
} CanFrame;

typedef struct {
    uint16_t pwm_us[8]; /* Zero disables pulses. */
    uint8_t mode[2];    /* A, B as encoded in 0x305. */
    uint8_t led;
    uint8_t po;
} BoardOutputs;

typedef struct {
    uint16_t pwm_us[8]; /* Active timer period, not the preload register. */
    uint16_t adc[2];
    uint8_t switches;   /* Active low translated to 1, prior to debounce. */
    uint8_t levels;     /* 0x306 B5 */
    uint8_t adc_valid;
    uint8_t faults;     /* 0x306 B7 bits 4..6 */
} BoardInputs;

/* Nonblocking adapters. A true return means a complete frame was queued. */
bool fw_can_send(const CanFrame *frame);
bool fw_uart_write(const uint8_t *data, uint8_t len);
uint8_t fw_uart_read(uint8_t *data, uint32_t now);

#endif
