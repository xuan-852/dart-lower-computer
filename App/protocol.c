#include "protocol.h"
#include "profile_internal.h"
#include "io.h"
#include <string.h>

enum {
    SYSTEM,
    CONFIG,
    WRITE,
    GROUP0,
    GROUP1,
    GROUP2,
    SERIAL,
    QUERY,
    STATUS,
    ACK,
    LEVELS,
    EDGE,
    ANALOG,
    SERIAL_RX,
    INFO,
    DIAG
};
enum { HEARTBEAT, HELLO, BEGIN, COMMIT, CANCEL, RELEASE, ARM };

typedef struct {
    Profile active, pending;
    Outputs out;
    uint32_t heartbeat_ms, written[PIN_COUNT], status_ms, diag_ms, uart_ms;
    uint16_t session;
    uint8_t last_system[8], last_config[8], count, expected, timers;
    uint8_t error, allowed, stream_seq[7], seen, heartbeat, uart_seq;
    bool editing, enabled, timeout;
    Link link;
} Device;
typedef struct {
    uint16_t raw, logic, candidate, valid;
    uint32_t changed[PIN_COUNT], sampled, report, adc_ms[4], event_ms;
    uint8_t period, adc_period[4], seq, adc_seq[4], event_seq, budget;
    bool first, immediate;
} Sampling;

static Device s;
static Sampling input;
static uint32_t lost_events;
static uint8_t faults;

static bool emit(uint8_t id, CanFrame *f)
{
    f->id = (uint16_t)(FW_BASE + id);
    return fw_can_send(f);
}

static void ack(const uint8_t *d, bool sys, enum Result result)
{
    if (result) s.error = (uint8_t)result;
    CanFrame f = {0,
                  {sys ? (uint8_t)(0x80U + d[2]) : d[0], d[1], sys ? 255U : d[2], d[3],
                   (uint8_t)result, 0, 0, 0}};
    put16(f.data + 6, sys ? get16(d + 4) : s.session);
    emit(ACK, &f);
}

static bool forward(uint8_t seq, uint8_t last)
{
    uint8_t diff = (uint8_t)(seq - last);
    return diff && diff < 128;
}

static void stop(void)
{
    s.enabled = false;
    s.allowed = 0;
    s.out = (Outputs){0};
}

static void schedule(uint32_t now)
{
    memset(&input, 0, sizeof input);
    input.first = true;
    input.report = now;
    for (unsigned i = 0; i < PIN_COUNT; ++i) {
        const Pin *p = &s.active.pin[i];
        if (p->mode != DIGITAL_IN) continue;
        input.valid |= pin_bit(i);
        if (p->flags & 16U) input.immediate = true;
        if (p->period && (!input.period || p->period < input.period)) input.period = p->period;
    }
    for (unsigned i = 0; i < ADC_COUNT; ++i) {
        const Pin *p = &s.active.pin[adc_pin(i)];
        uint8_t *period = &input.adc_period[i / 3];
        input.adc_ms[i / 3] = now;
        if (p->mode == ADC_IN && (!*period || p->period < *period)) *period = p->period;
    }
}

static void reset(uint32_t now)
{
    const Link link = s.link;
    memset(&s, 0, sizeof s);
    s.link = link;
    s.active = blank(0);
    s.status_ms = s.diag_ms = s.heartbeat_ms = now;
    schedule(now);
    (void)io_configure(&s.active);
}

void proto_init(uint32_t now)
{
    s.link = (Link){0};
    faults = 0;
    lost_events = 0;
    reset(now);
}

const Profile *proto_profile(void) { return &s.active; }
const Outputs *proto_outputs(void) { return &s.out; }
bool proto_enabled(void) { return s.enabled; }

static void expire(uint32_t now)
{
    if (s.session && (s.link.bus_off || now - s.heartbeat_ms >= TIMEOUT_MS)) {
        stop();
        s.timeout = true;
        s.editing = false;
    }
    for (unsigned i = 0; i < PIN_COUNT; ++i) {
        if (now - s.written[i] >= TIMEOUT_MS) s.out.drive &= (uint16_t)~pin_bit(i);
    }
}

static enum Result system_command(const uint8_t *d, uint32_t now)
{
    const uint16_t session = get16(d + 4);
    const uint8_t flags = d[0], op = d[2], v = d[3], arg = d[6];
    if (flags & 2U) {
        stop();
        return OK;
    }
    if (!session || flags > 1 || op > ARM || d[7]) return INVALID;
    if (op != ARM && op != HEARTBEAT && (flags || (op != BEGIN && arg))) return INVALID;
    if (op == HELLO) {
        if (v) return INVALID;
        if (s.session == session) return OK;
        reset(now);
        s.session = session;
    } else {
        if (s.session != session) return SESSION;
        if (!memcmp(s.last_system, d, 8)) {
            if ((op == ARM && !s.enabled) || (op == BEGIN && !s.editing)) return WRONG_STATE;
            return OK;
        }
        if (!forward(d[1], s.last_system[1])) return INVALID;
        switch (op) {
        case BEGIN:
            if (!v || v == s.active.version) return VERSION;
            if (arg > 64) return INVALID;
            s.timeout = false;
            stop();
            s.pending = blank(v);
            s.editing = true;
            s.count = s.timers = 0;
            s.expected = arg;
            break;
        case COMMIT: {
            if (!s.editing || v != s.pending.version) return VERSION;
            if (s.count != s.expected) return INCOMPLETE;
            enum Result r = validate(&s.pending);
            if (r) return r;
            if (!io_configure(&s.pending)) {
                s.active = blank(0);
                (void)io_configure(&s.active);
                s.editing = false;
                schedule(now);
                return HARDWARE;
            }
            s.active = s.pending;
            s.editing = false;
            s.seen = 0;
            s.timeout = false;
            schedule(now);
            break;
        }
        case CANCEL:
            if (!s.editing || v != s.pending.version) return VERSION;
            s.editing = false;
            break;
        case RELEASE:
            reset(now);
            return OK;
        case HEARTBEAT:
        case ARM:
            if (!flags) stop();
            if (v != (s.editing ? s.pending.version : s.active.version)) return VERSION;
            if (flags) {
                if (!v || s.editing || s.link.bus_off || (!s.enabled && op != ARM))
                    return WRONG_STATE;
                for (unsigned i = 0; i < PWM_COUNT; ++i) {
                    if ((arg & pin_bit(i)) && s.active.pin[i].mode != PWM_OUT) return CONFLICT;
                }
                s.enabled = true;
                s.timeout = false;
                s.out.drive &= (uint16_t)~(s.allowed & ~arg);
                s.allowed = arg;
            } else if (op == ARM || arg)
                return INVALID;
            else
                s.timeout = false;
            break;
        default:
            return INVALID;
        }
    }
    memcpy(s.last_system, d, 8);
    s.heartbeat_ms = now;
    return OK;
}

static enum Result configure(const uint8_t *d)
{
    if (!s.session) return SESSION;
    if (!s.editing) return WRONG_STATE;
    if (d[3] != s.pending.version) return VERSION;
    if (s.count && !memcmp(s.last_config, d, 8)) return OK;
    if (d[1] != s.count + 1U || s.count >= s.expected) return INCOMPLETE;
    enum Result r = edit(&s.pending, d, &s.timers);
    if (!r) {
        ++s.count;
        memcpy(s.last_config, d, 8);
    }
    return r;
}

static void drive(unsigned i, uint16_t value, uint32_t now)
{
    s.out.drive |= pin_bit(i);
    s.out.value[i] = value;
    s.written[i] = now;
}

static enum Result control(unsigned id, const uint8_t *d, uint32_t now)
{
    if (!s.enabled) return WRONG_STATE;
    if (d[1] != s.active.version) return VERSION;
    if ((s.seen & pin_bit(id)) && !forward(d[0], s.stream_seq[id])) return INVALID;
    if (id == WRITE) {
        if (get16(d + 6) != s.session) return SESSION;
        const uint16_t mask = get16(d + 2), levels = get16(d + 4);
        for (unsigned i = 0; i < PIN_COUNT; ++i)
            if ((mask & pin_bit(i)) && s.active.pin[i].mode != DIGITAL_OUT) return CONFLICT;
        for (unsigned i = 0; i < PIN_COUNT; ++i)
            if (mask & pin_bit(i)) drive(i, (levels & pin_bit(i)) ? 1U : 0U, now);
    } else if (id == SERIAL) {
        if (!s.active.baud || !d[2] || d[2] > 5) return INVALID;
        if (!fw_uart_write(d + 3, d[2])) return HARDWARE;
    } else {
        unsigned base = 3U * (id - GROUP0);
        for (unsigned k = 0; k < 3; ++k) {
            unsigned i = base + k;
            uint16_t value = get16(d + 2 + 2 * k);
            if (!(s.allowed & pin_bit(i))) {
                if (value) return CONFLICT;
                continue;
            }
            const Pin *p = &s.active.pin[i];
            if (value < p->low || value > p->high) return INVALID;
        }
        for (unsigned k = 0; k < 3; ++k)
            if (s.allowed & pin_bit(base + k)) drive(base + k, get16(d + 2 + 2 * k), now);
    }
    s.stream_seq[id] = d[0];
    s.seen |= (uint8_t)pin_bit(id);
    return OK;
}

static void query(const uint8_t *d)
{
    const unsigned i = d[2];
    CanFrame f = {0, {d[0], d[1], d[2], s.active.version}};
    uint8_t *p = f.data + 4;
    if (d[0] == 1 && i < PIN_COUNT) {
        p[0] = s.active.pin[i].mode;
        p[1] = s.active.pin[i].option;
        put16(p + 2, capabilities(i));
    } else if (d[0] == 2 && i < 2) {
        put32(p, timer_period(s.active.hz[i]));
    } else if (d[0] == 3 && i < PIN_COUNT) {
        put16(p, s.out.value[i]);
        p[2] = (s.out.drive & pin_bit(i)) != 0;
    } else if (d[0] == 4) {
        p[0] = 2;
        p[2] = FW_NODE_ID;
        p[3] = PIN_COUNT;
    } else
        return;
    emit(INFO, &f);
}

void proto_receive(const CanFrame *f, uint32_t now)
{
    unsigned id = f->id - FW_BASE;
    if (id > QUERY) return;
    expire(now);
    const uint8_t *d = f->data;
    enum Result r = OK;
    if (id == SYSTEM) {
        r = system_command(d, now);
        if (d[2] || r || (d[0] & 2U)) ack(d, true, r);
    } else if (id == CONFIG) {
        ack(d, false, configure(d));
    } else if (id == QUERY) {
        query(d);
    } else {
        r = control(id, d, now);
        if (r) s.error = (uint8_t)r;
    }
}

static void sample(uint32_t now, uint16_t raw)
{
    const bool gap = now - input.sampled > 1U;
    input.sampled = now;
    input.raw = raw & input.valid;
    if (now - input.event_ms >= 10U) {
        input.event_ms = now;
        input.budget = 0;
    }
    for (unsigned i = 0; i < PIN_COUNT; ++i) {
        const uint16_t bit = pin_bit(i);
        if (!(input.valid & bit)) continue;
        const Pin *p = &s.active.pin[i];
        const bool high = ((raw & bit) != 0) != ((p->flags & 1U) != 0);
        if (input.first) {
            if (high) input.logic |= bit;
            input.candidate = input.logic;
            continue;
        }
        if (gap || high != ((input.candidate & bit) != 0)) {
            input.changed[i] = now;
            input.candidate = (uint16_t)((input.candidate & (uint16_t)~bit) | (high ? bit : 0U));
        }
        if (high == ((input.logic & bit) != 0) || now - input.changed[i] < p->debounce) continue;
        input.logic ^= bit;
        if (!(p->flags & (high ? 2U : 4U))) continue;
        CanFrame f = {0, {(uint8_t)i, high, input.event_seq++, s.active.version}};
        put32(f.data + 4, now * 1000U);
        if (input.budget >= 8 || !emit(EDGE, &f))
            ++lost_events;
        else
            ++input.budget;
    }
    input.first = false;
    if (input.immediate || (input.period && now - input.report >= input.period)) {
        input.immediate = false;
        input.report = now;
        CanFrame f = {0};
        put16(f.data, input.raw);
        put16(f.data + 2, input.logic);
        put16(f.data + 4, input.valid);
        f.data[6] = input.seq++;
        f.data[7] = s.active.version;
        emit(LEVELS, &f);
    }
}

static void analog(uint32_t now, const Inputs *in)
{
    for (unsigned g = 0; g < 4; ++g) {
        if (!input.adc_period[g] || now - input.adc_ms[g] < input.adc_period[g]) continue;
        input.adc_ms[g] = now;
        CanFrame f = {0, {(uint8_t)g, input.adc_seq[g]++}};
        for (unsigned k = 0; k < 3; ++k) {
            unsigned i = g * 3 + k;
            uint16_t value = UINT16_MAX;
            if (i < ADC_COUNT && s.active.pin[adc_pin(i)].mode == ADC_IN) value = in->adc[i];
            put16(f.data + 2 + 2 * k, value);
        }
        emit(ANALOG, &f);
    }
}

void proto_tick(const Inputs *in, const Link *link, uint32_t now)
{
    if (link->bus_off_events != s.link.bus_off_events && s.session) {
        stop();
        s.timeout = true;
        s.editing = false;
    }
    s.link = *link;
    expire(now);
    faults |= in->faults;
    if (now - s.status_ms >= 20U) {
        s.status_ms = now;
        uint8_t flags =
            (uint8_t)((s.session ? 1U : 0U) | (s.active.version ? 2U : 0U) | (s.enabled ? 4U : 0U) |
                      (s.timeout ? 8U : 0U) | (s.editing ? 16U : 0U) | ((faults & 64U) ? 32U : 0U) |
                      (lost_events ? 64U : 0U) | ((faults & 48U) ? 128U : 0U));
        CanFrame f = {
            0,
            {flags, s.last_system[1], s.heartbeat++, s.active.version, 0, 0, s.error, link->mhz}};
        put16(f.data + 4, s.session);
        emit(STATUS, &f);
    }
    if (now - s.diag_ms >= 100U) {
        s.diag_ms = now;
        CanFrame f = {0,
                      {link->tec, link->rec, (uint8_t)link->bus_off_events, (uint8_t)lost_events, 0,
                       0, (uint8_t)(faults & 48U), s.error}};
        put16(f.data + 4, s.out.drive);
        emit(DIAG, &f);
    }
    sample(now, in->raw);
    analog(now, in);
    if (s.active.baud && now - s.uart_ms >= 5U) {
        s.uart_ms = now;
        CanFrame f = {0};
        f.data[1] = fw_uart_read(f.data + 2, now);
        if (f.data[1]) {
            f.data[0] = s.uart_seq++;
            emit(SERIAL_RX, &f);
        }
    }
}
