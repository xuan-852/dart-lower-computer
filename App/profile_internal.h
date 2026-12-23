#ifndef PROFILE_INTERNAL_H
#define PROFILE_INTERNAL_H
/* Validation used only by the protocol owner. No HAL calls here. */
#include "fw_port.h"
#include <string.h>
enum Result {
    OK,
    RESOURCE,
    UNSUPPORTED,
    CONFLICT,
    INVALID,
    SESSION,
    VERSION,
    HARDWARE,
    WRONG_STATE,
    DENIED,
    INCOMPLETE
};

static uint16_t get16(const uint8_t *d) { return (uint16_t)(d[0] | ((uint16_t)d[1] << 8)); }

static void put16(uint8_t *d, uint16_t v)
{
    d[0] = (uint8_t)v;
    d[1] = (uint8_t)(v >> 8);
}

static void put32(uint8_t *d, uint32_t v)
{
    put16(d, (uint16_t)v);
    put16(d + 2, (uint16_t)(v >> 16));
}

static uint16_t capabilities(unsigned i)
{
    return (uint16_t)(0x78dU | (i == 8 ? 0U : 18U) | (i < 8 ? 32U : 0U) |
                      (i < 8 || i >= 14 ? 64U : 0U));
}

static Profile blank(uint8_t version)
{
    Profile p;
    memset(&p, 0, sizeof p);
    p.version = version;
    p.hz[0] = p.hz[1] = 50;
    return p;
}

static enum Result edit(Profile *p, const uint8_t *d, uint8_t *timers)
{
    const uint8_t op = d[0], i = d[2], a = d[4], b = d[5], c = d[6], e = d[7];
    const uint32_t value = get16(d + 4) | ((uint32_t)get16(d + 6) << 16);
    if (op == 6) {
        if (i > 1) return RESOURCE;
        if (value < 20 || value > 20000) return INVALID;
        if ((*timers & pin_bit(i)) && p->hz[i] != value) return CONFLICT;
        *timers |= (uint8_t)pin_bit(i);
        p->hz[i] = value;
        return OK;
    }
    if (op == 8) {
        if (i != 0) return RESOURCE;
        if (value != 9600 && value != 19200 && value != 38400 && value != 57600 && value != 115200)
            return INVALID;
        p->baud = value;
        return OK;
    }
    if (i >= PIN_COUNT) return RESOURCE;
    Pin pin = {0};
    pin.mode = op;
    pin.option = a;
    switch (op) {
    case RELEASE_PIN:
        if (value) return INVALID;
        pin.mode = FREE_PIN;
        break;
    case DIGITAL_IN:
        if (a > 2 || b > 31 || (e && e < 5)) return INVALID;
        pin.flags = b;
        pin.debounce = c;
        pin.period = e;
        break;
    case DIGITAL_OUT:
        if (!(capabilities(i) & 2U)) return DENIED;
        if (value > 1) return INVALID;
        break;
    case PWM_OUT:
        if (!(capabilities(i) & 32U)) return UNSUPPORTED;
        if (a > 1 || b > 1 || c || e) return INVALID;
        pin.flags = b;
        pin.high = UINT16_MAX;
        break;
    case ADC_IN:
        if (!(capabilities(i) & 64U)) return UNSUPPORTED;
        if (value < 10 || value > 255) return INVALID;
        pin.period = a;
        break;
    case 12:
        if (p->pin[i].mode != PWM_OUT) return WRONG_STATE;
        pin = p->pin[i];
        pin.low = get16(d + 4);
        pin.high = get16(d + 6);
        if (pin.low > pin.high) return INVALID;
        break;
    default:
        return UNSUPPORTED;
    }
    p->pin[i] = pin;
    return OK;
}

static enum Result validate(Profile *p)
{
    for (unsigned i = 0; i < PWM_COUNT; ++i) {
        Pin *pin = &p->pin[i];
        if (pin->mode != PWM_OUT || !pin->option) continue;
        const uint16_t period = (uint16_t)timer_period(p->hz[i / 4]);
        if (pin->high == UINT16_MAX) pin->high = period;
        if (pin->high > period || pin->low > pin->high) return INVALID;
    }
    return OK;
}
#endif
