/* Run the real scheduler and protocol together, with a simulated board. */
#include "firmware.h"
#include "io.h"
#include "can_bus.h"
#include "stm32f1xx_hal.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

CAN_HandleTypeDef hcan;
static uint32_t now;
static unsigned starts, samples, pending, status_count;
static bool serial_enabled, locked_before_start, observed_disable;
static CanFrame command[2], report, extended, capability;
static BoardOutputs outputs;
static BoardInputs inputs;

uint32_t HAL_GetTick(void) { return now; }
HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef *handle)
{
    assert(handle == &hcan);
    return HAL_OK;
}

void io_init(void) { }
void io_read(BoardInputs *in) { *in = inputs; ++samples; }
void io_apply(const BoardOutputs *out) { outputs = *out; }
void io_serial_poll(bool enabled, bool subscribed, uint32_t tick)
{
    assert(tick == now && !subscribed);
    if (serial_enabled && !enabled) observed_disable = true;
    serial_enabled = enabled;
}
bool fw_uart_write(const uint8_t *d, uint8_t len) { (void)d; (void)len; return true; }
uint8_t fw_uart_read(uint8_t *d, uint32_t tick) { (void)d; (void)tick; return 0; }

bool can_bus_start(uint8_t node)
{
    assert(node == FW_NODE_ID);
    locked_before_start = outputs.pwm_us[0] == FW_LOCK_US;
    return ++starts > 1U; /* No CAN at power-up. */
}
bool can_bus_read(CanFrame *f, uint32_t tick)
{
    assert(tick == now);
    if (!pending) return false;
    *f = command[0];
    command[0] = command[1];
    --pending;
    return true;
}
void can_bus_poll(uint32_t tick) { assert(tick == now); }
uint8_t can_bus_faults(void) { return 0; }
bool fw_can_send(const CanFrame *f)
{
    if (starts < 2) return false;
    if (f->id == 0x302) {
        if (status_count) assert(f->data[3] == (uint8_t)(report.data[3] + 1));
        report = *f;
        ++status_count;
    } else if (f->id == 0x306) {
        extended = *f;
    } else if (f->id == 0x30B) {
        capability = *f;
    }
    return true;
}

static void advance(uint32_t count)
{
    for (uint32_t i = 0; i < count; ++i) {
        ++now;
        firmware_poll();
        const unsigned before = samples;
        firmware_poll();
        assert(before == samples); /* Exactly one sample per tick. */
    }
}

static void issue(CanFrame frame)
{
    command[0] = frame;
    pending = 1;
    firmware_poll();
    assert(!pending);
}

static void host_sequence(void)
{
    const unsigned before = status_count;
    const uint32_t received = bench.rx_301;
    for (unsigned i = 0; i < 300; ++i) {
        const uint8_t seq = (uint8_t)i;
        issue((CanFrame){0x301, {1, seq}});
        if (i % 50U == 0) {
            issue((CanFrame){0x30A, {1, 1}});
            assert(capability.id == 0x30B && capability.data[7] == 1);
        }
        if (i % 10U == 0) issue((CanFrame){0x305, {seq, 1, 1}});
        inputs.levels = 7;
        advance(10);
        assert(report.data[2] == seq && !report.data[1] && !outputs.pwm_us[0]);
        assert(outputs.led == ((now / 500U) & 1U));
    }
    assert(status_count == before + 300 && bench.rx_301 == received + 300);
    assert(bench.last_seq == 43 && bench.enabled && bench.can_started);
    assert(extended.id == 0x306 && extended.data[4] == 0x11 && extended.data[5] == 7);
    inputs.switches = 0;
    advance(4);
    for (unsigned i = 0; i < 5; ++i) {
        const uint32_t edges = bench.di_edges[i];
        inputs.switches = (uint8_t)(1U << i);
        advance(4);
        assert(report.data[0] == inputs.switches);
        inputs.switches = 0;
        advance(4);
        assert(!report.data[0] && bench.di_edges[i] == edges + 2);
    }
    issue((CanFrame){0x301, {1, 44}});
    advance(299);
    assert(bench.enabled);
    advance(1);
    assert(!bench.enabled && outputs.pwm_us[0] == FW_LOCK_US);
    advance(200);
    assert(report.data[1] == 1 && report.data[2] == 44);
    issue((CanFrame){0x301, {1, 45}});
    advance(10);
    assert(bench.enabled && !report.data[1] && report.data[2] == 45);
}

int main(void)
{
    firmware_init();
    assert(locked_before_start && !serial_enabled);
    firmware_poll();
    advance(499);
    assert(starts == 1 && outputs.pwm_us[0] == FW_LOCK_US);
    advance(11);
    assert(starts == 2 && status_count == 1 && report.data[1] == 1);
    command[0] = (CanFrame){0x301, {1, 23}};
    pending = 1;
    firmware_poll();
    assert(serial_enabled && outputs.pwm_us[0] == 0);
    inputs.switches = 0x12;
    advance(4);
    assert(status_count == 2 && report.data[0] == 0x12 && report.data[1] == 0);
    assert(report.data[2] == 23);
    command[0] = (CanFrame){0x301, {0, 24}};
    command[1] = (CanFrame){0x301, {1, 25}};
    pending = 2;
    firmware_poll();
    assert(observed_disable && serial_enabled && !pending);
    advance(299);
    assert(outputs.pwm_us[0] == 0);
    advance(1);
    assert(!serial_enabled && outputs.pwm_us[0] == FW_LOCK_US);
    advance(6);
    assert(report.data[1] == 1 && report.data[2] == 25);
    host_sequence();
    puts("PASS: bench host (300 frames, wrap, subscription, 5 DI, stop/resume)");
    puts("PASS: scheduler (CAN retry, sample cadence, queued disable, timeout)");
    return 0;
}
