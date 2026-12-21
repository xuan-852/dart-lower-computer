#include "protocol.h"
#include <string.h>

/* The low nibble identifies a message within this node's 16-ID block. */
enum {
    CONTROL = 1, STATUS, PWM_3_5, PWM_6_8, BOARD_IO, BOARD_STATUS,
    ANALOG, UART_TX, UART_RX, SUBSCRIBE, CAPABILITIES
};
enum {
    SUB_STATUS = 1, SUB_ADC = 2, SUB_UART = 4,
    UART_TX_DROP = 0x10, CAN_DROP = 0x40,
    CONTROL_TIMEOUT_MS = 300, SUBSCRIPTION_MS = 1000,
    STATUS_MS = 10, EXTENDED_MS = 50, UART_GAP_MS = 10, DEBOUNCE_MS = 3,
    PWM_MIN_US = 500, PWM_MAX_US = 2500, MODE_ADC = 4
};

typedef struct {
    uint32_t updated_ms;
    uint8_t ack;
    bool active;
} Extension;

typedef struct {
    BoardOutputs requested;
    Extension ext[3];                  /* PWM3-5, PWM6-8, GPIO */
    uint16_t base;
    uint8_t node, po_mask, faults;
    bool enabled, timed_out;
    uint8_t ack, heartbeat;
    uint32_t control_ms, status_ms;

    uint32_t sample_ms, changed_ms[5];
    uint8_t candidate, switches;

    uint8_t subscriptions, adc_seq, uart_seq;
    uint32_t subscribed_ms, extended_ms, uart_tx_ms, uart_rx_ms;
} Protocol;

static Protocol state;

static uint16_t read_le(const uint8_t *src)
{
    return (uint16_t)(src[0] | ((uint16_t)src[1] << 8));
}

static void write_le(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8);
}

static bool zeros_from(const uint8_t *data, unsigned start)
{
    for (unsigned i = start; i < 8; ++i) {
        if (data[i] != 0) return false;
    }
    return true;
}

/* One emission after a late poll, without moving the original phase. */
static bool due(uint32_t now, uint32_t *last, uint32_t period)
{
    const uint32_t elapsed = now - *last;
    if (elapsed < period) return false;
    *last += elapsed - elapsed % period;
    return true;
}

static uint16_t pulse(const uint8_t *src, bool zero_disables)
{
    uint16_t us = read_le(src);
    if (zero_disables && us == 0) return 0;
    if (us < PWM_MIN_US) return PWM_MIN_US;
    if (us > PWM_MAX_US) return PWM_MAX_US;
    return us;
}

static bool send(CanFrame *frame, unsigned type)
{
    frame->id = (uint16_t)(state.base + type);
    if (fw_can_send(frame)) return true;
    state.faults |= CAN_DROP;
    return false;
}

static void lock_outputs(void)
{
    state.enabled = false;
    memset(&state.requested, 0, sizeof(state.requested));
    state.requested.pwm_us[0] = FW_LOCK_US;
    for (unsigned i = 0; i < 3; ++i) state.ext[i].active = false;
}

void proto_init(uint8_t node, uint8_t po_mask, uint32_t now)
{
    memset(&state, 0, sizeof(state));
    state.node = (uint8_t)(node & 0x0fU);
    state.base = (uint16_t)(0x300U + 0x10U * state.node);
    state.po_mask = (uint8_t)(po_mask & 3U); /* PO3 belongs to local safety. */
    state.control_ms = now;
    state.status_ms = now;
    state.sample_ms = now - 1U;
    state.uart_tx_ms = now - UART_GAP_MS;
    state.uart_rx_ms = now - UART_GAP_MS;
    lock_outputs();
}

const BoardOutputs *proto_outputs(void) { return &state.requested; }
bool proto_enabled(void) { return state.enabled; }
bool proto_uart_subscribed(void) { return (state.subscriptions & SUB_UART) != 0; }

/* Check before accepting a frame too. Resuming after a missed deadline must
 * never revive previously latched auxiliary outputs, even between polls. */
static void expire(uint32_t now)
{
    BoardOutputs *out = &state.requested;
    if (!state.timed_out && now - state.control_ms >= CONTROL_TIMEOUT_MS) {
        lock_outputs();
        state.timed_out = true;
    }
    for (unsigned group = 0; group < 3; ++group) {
        Extension *ext = &state.ext[group];
        if (!ext->active || now - ext->updated_ms < CONTROL_TIMEOUT_MS) continue;
        ext->active = false;
        if (group < 2) {
            memset(&out->pwm_us[2 + 3 * group], 0, 3 * sizeof(uint16_t));
        } else {
            out->mode[0] = out->mode[1] = out->led = out->po = 0;
        }
    }
    if (state.subscriptions && now - state.subscribed_ms >= SUBSCRIPTION_MS) {
        state.subscriptions = 0;
    }
}

static void accept_control(const uint8_t *data, uint32_t now)
{
    if ((data[0] & 0xfcU) || !zeros_from(data, 6)) return;
    state.ack = data[1]; /* Sequence number is diagnostic, not a validity gate. */
    state.control_ms = now;
    if (!(data[0] & 1U)) {
        lock_outputs(); /* A disable frame cannot clear a latched timeout. */
        return;
    }
    state.enabled = true;
    state.timed_out = false;
    state.requested.pwm_us[0] = (data[0] & 2U) ? pulse(data + 2, false) : 0;
    state.requested.pwm_us[1] = pulse(data + 4, true);
}

static void accept_extension(unsigned group, const uint8_t *data, uint32_t now)
{
    BoardOutputs *out = &state.requested;
    if (group < 2) {
        if (data[1] != 0) return;
        for (unsigned i = 0; i < 3; ++i) {
            out->pwm_us[2 + 3 * group + i] = pulse(data + 2 + 2 * i, true);
        }
    } else {
        if (data[1] > MODE_ADC || data[2] > MODE_ADC || data[3] > 1 ||
            (data[4] & ~state.po_mask) || !zeros_from(data, 5)) return;
        out->mode[0] = data[1];
        out->mode[1] = data[2];
        out->led = data[3];
        out->po = data[4];
    }
    state.ext[group].ack = data[0];
    state.ext[group].updated_ms = now;
    state.ext[group].active = true;
}

static void accept_subscription(const uint8_t *data, uint32_t now)
{
    CanFrame f = {0};
    if ((data[1] & 0xf8U) || !zeros_from(data, 2)) return;
    if (!state.subscriptions) state.extended_ms = now;
    state.subscriptions = data[1];
    state.subscribed_ms = now;
    f.data[0] = data[0];
    f.data[1] = 1; /* v1.0 */
    f.data[3] = state.node;
    f.data[4] = state.po_mask ? 0x3fU : 0x2fU;
    f.data[5] = 0xffU;
    f.data[6] = state.po_mask;
    f.data[7] = state.subscriptions;
    send(&f, CAPABILITIES);
}

static void accept_uart(const uint8_t *data, uint32_t now)
{
    const uint8_t size = data[1];
    if (size == 0 || size > 6 || !zeros_from(data, 2U + size)) return;
    if (now - state.uart_tx_ms < UART_GAP_MS) return;
    state.uart_tx_ms = now;
    if (!fw_uart_write(data + 2, size)) state.faults |= UART_TX_DROP;
}

void proto_receive(const CanFrame *frame, uint32_t now)
{
    const unsigned type = (unsigned)frame->id - state.base;
    expire(now);
    if (type == CONTROL) {
        accept_control(frame->data, now);
    } else if (type == SUBSCRIBE) {
        accept_subscription(frame->data, now);
    } else if (state.enabled) {
        if (type >= PWM_3_5 && type <= BOARD_IO) {
            accept_extension(type - PWM_3_5, frame->data, now);
        } else if (type == UART_TX) {
            accept_uart(frame->data, now);
        }
    }
}

/* One candidate timer per input. A sampling gap cannot count as stable time. */
static bool sample_switches(uint8_t raw, uint32_t now)
{
    uint8_t before = state.switches;
    bool gap = now - state.sample_ms > 1U;
    if (state.sample_ms == now) return false;
    state.sample_ms = now;
    for (unsigned ch = 0; ch < 5; ++ch) {
        const uint8_t bit = (uint8_t)(1U << ch);
        if (gap || ((raw ^ state.candidate) & bit)) {
            state.changed_ms[ch] = now;
        } else if (((raw ^ before) & bit) && now - state.changed_ms[ch] >= DEBOUNCE_MS) {
            state.switches ^= bit;
        }
    }
    state.candidate = raw;
    return before != state.switches;
}

static void send_status(const BoardInputs *in)
{
    CanFrame f = {0};
    f.data[0] = state.switches;
    f.data[1] = state.timed_out ? 1U : 0U;
    f.data[2] = state.ack;
    f.data[3] = state.heartbeat;
    write_le(f.data + 4, in->pwm_us[0]);
    if (send(&f, STATUS)) ++state.heartbeat;
}

static void send_board_status(const BoardInputs *in)
{
    CanFrame f = {0};
    f.data[7] = (uint8_t)(state.faults | (state.enabled ? 1U : 0U));
    for (unsigned i = 0; i < 3; ++i) {
        f.data[i] = state.ext[i].ack;
        if (state.ext[i].active) f.data[7] |= (uint8_t)(2U << i);
    }
    for (unsigned i = 0; i < 8; ++i) {
        if (in->pwm_us[i]) f.data[3] |= (uint8_t)(1U << i);
    }
    f.data[5] = in->levels & 0x0cU;
    for (unsigned i = 0; i < 2; ++i) {
        const uint8_t mode = state.requested.mode[i];
        f.data[4] |= (uint8_t)(mode << (4 * i));
        if (mode > 0 && mode < MODE_ADC) f.data[5] |= in->levels & (uint8_t)(1U << i);
    }
    f.data[6] = state.requested.po;
    send(&f, BOARD_STATUS);
}

static void send_analog(const BoardInputs *in)
{
    CanFrame f = {0};
    f.data[0] = state.adc_seq;
    for (unsigned i = 0; i < 2; ++i) {
        const uint8_t bit = (uint8_t)(1U << i);
        if (state.requested.mode[i] == MODE_ADC && (in->adc_valid & bit)) {
            f.data[1] |= bit;
            write_le(f.data + 2 + 2 * i, in->adc[i] & 0x0fffU);
        }
    }
    if (send(&f, ANALOG)) ++state.adc_seq;
}

static void forward_uart(uint32_t now)
{
    CanFrame f = {0};
    if (now - state.uart_rx_ms < UART_GAP_MS) return;
    f.data[1] = fw_uart_read(f.data + 2, now);
    if (f.data[1] == 0) return;
    state.uart_rx_ms = now;
    f.data[0] = state.uart_seq++; /* A dropped fragment leaves a visible gap. */
    send(&f, UART_RX);
}

void proto_tick(const BoardInputs *in, uint32_t now)
{
    expire(now);
    state.faults = (uint8_t)(state.faults | (in->faults & 0x70U));
    if (sample_switches(in->switches, now)) send_status(in);
    if (due(now, &state.status_ms, STATUS_MS)) send_status(in);
    if (state.subscriptions && due(now, &state.extended_ms, EXTENDED_MS)) {
        if (state.subscriptions & SUB_STATUS) send_board_status(in);
        if (state.subscriptions & SUB_ADC) send_analog(in);
    }
    if (proto_uart_subscribed()) forward_uart(now);
}
