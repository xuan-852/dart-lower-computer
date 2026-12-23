#ifndef FW_PORT_H
#define FW_PORT_H
#include <stdint.h>
#include <stdbool.h>

#ifndef FW_NODE_ID
#define FW_NODE_ID 0U
#endif
#if FW_NODE_ID > 15
#error Invalid CAN node
#endif
#ifndef FW_USE_HSI
#define FW_USE_HSI 0
#endif
#define FW_BASE (0x400U + 16U * FW_NODE_ID)
enum { PIN_COUNT = 16, PWM_COUNT = 8, ADC_COUNT = 10, TIMEOUT_MS = 300 };
enum { FREE_PIN, RELEASE_PIN, DIGITAL_IN, DIGITAL_OUT, PWM_OUT, ADC_IN };
typedef struct {
    uint16_t id;
    uint8_t data[8];
} CanFrame;
typedef struct {
    uint8_t mode, option, flags, debounce, period;
    uint16_t low, high;
} Pin;
typedef struct {
    Pin pin[PIN_COUNT];
    uint32_t hz[2], baud;
    uint8_t version;
} Profile;
typedef struct {
    uint16_t drive, value[PIN_COUNT];
} Outputs;
typedef struct {
    uint16_t raw, adc[ADC_COUNT];
    uint8_t faults;
} Inputs;

static inline uint16_t pin_bit(unsigned i) { return (uint16_t)(1U << i); }
static inline unsigned adc_pin(unsigned ch)
{
    static const uint8_t pins[ADC_COUNT] = {0, 1, 2, 3, 14, 15, 4, 5, 6, 7};
    return pins[ch];
}
static inline uint32_t timer_period(uint32_t hz) { return (1000000U + hz / 2U) / hz; }
bool fw_can_send(const CanFrame *frame);
bool fw_uart_write(const uint8_t *data, uint8_t len);
uint8_t fw_uart_read(uint8_t *data, uint32_t now);
#endif
