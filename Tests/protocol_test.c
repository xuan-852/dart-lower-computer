/* Host only. No STM32 headers, HAL, device or bus required. */
#include "protocol.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(expr) do { if (!(expr)) fail(__func__, __LINE__, #expr); } while (0)
#define RX(time, id, ...) proto_receive(&(CanFrame){(id), {__VA_ARGS__}}, (time))

static BoardInputs inputs;
static CanFrame sent[512];
static unsigned count, writes, reads;
static bool block_can, block_uart;
static uint8_t uart_tx[6], uart_tx_size, uart_rx[6], uart_rx_size;

static void fail(const char *name, int line, const char *expression)
{
    fprintf(stderr, "%s:%d failed: %s\n", name, line, expression);
    exit(EXIT_FAILURE);
}

bool fw_can_send(const CanFrame *frame)
{
    if (block_can) return false;
    CHECK(count < sizeof(sent) / sizeof(sent[0]));
    sent[count++] = *frame;
    return true;
}

bool fw_uart_write(const uint8_t *data, uint8_t size)
{
    if (block_uart) return false;
    CHECK(size > 0 && size <= sizeof(uart_tx));
    ++writes;
    memcpy(uart_tx, data, size);
    uart_tx_size = size;
    return true;
}

uint8_t fw_uart_read(uint8_t *data, uint32_t now)
{
    const uint8_t size = uart_rx_size;
    (void)now;
    ++reads;
    memcpy(data, uart_rx, size);
    uart_rx_size = 0;
    return size;
}

static void start(uint8_t node, uint8_t po, uint32_t now)
{
    memset(&inputs, 0, sizeof(inputs));
    inputs.pwm_us[0] = FW_LOCK_US;
    count = writes = reads = uart_tx_size = uart_rx_size = 0;
    block_can = block_uart = false;
    proto_init(node, po, now);
}

static void expect(unsigned index, uint16_t id, const uint8_t bytes[8])
{
    CHECK(index < count);
    CHECK(sent[index].id == id);
    CHECK(memcmp(sent[index].data, bytes, 8) == 0);
}

static void check_safe(void)
{
    const BoardOutputs *out = proto_outputs();
    CHECK(!proto_enabled());
    CHECK(out->pwm_us[0] == FW_LOCK_US);
    for (unsigned i = 1; i < 8; ++i) CHECK(out->pwm_us[i] == 0);
    CHECK(!out->mode[0] && !out->mode[1] && !out->led && !out->po);
}

static void startup_and_timeout(void)
{
    start(0, 0, 0);
    check_safe();
    for (uint32_t i = 0; i <= 300; ++i) proto_tick(&inputs, i);
    CHECK(count == 30);
    expect(0, 0x302, (uint8_t[8]){0,0,0,0,0x0c,0x08});
    expect(28, 0x302, (uint8_t[8]){0,0,0,28,0x0c,0x08});
    expect(29, 0x302, (uint8_t[8]){0,1,0,29,0x0c,0x08});

    RX(301, 0x301, 0, 42); /* New disable acks, but does not clear timeout. */
    proto_tick(&inputs, 310);
    expect(30, 0x302, (uint8_t[8]){0,1,42,30,0x0c,0x08});
    RX(311, 0x301, 1, 43);
    CHECK(proto_enabled() && proto_outputs()->pwm_us[0] == 0);
    inputs.pwm_us[0] = 0;
    proto_tick(&inputs, 320);
    expect(31, 0x302, (uint8_t[8]){0,0,43,31});
    RX(609, 0x301, 7, 44);          /* Reserved flag. */
    RX(609, 0x301, 3, 45, 0,0,0,0,1);
    RX(609, 0x301, 3, 46, 0,0,0,0,0,1);
    RX(609, 0x311, 3, 47);          /* Other node. */
    RX(609, 0x302, 3, 48);          /* Wrong direction. */
    RX(610, 0x303, 1, 0, 1);
    CHECK(proto_outputs()->pwm_us[2] == 500);
    proto_tick(&inputs, 610);
    CHECK(proto_enabled());
    RX(611, 0x304, 2, 0, 1);       /* Expire even before the tick. */
    check_safe();
    proto_tick(&inputs, 620);
    expect(count - 1, 0x302, (uint8_t[8]){0,1,43,33});
    RX(621, 0x301, 3, 49, 0xdc, 5);
    CHECK(proto_outputs()->pwm_us[0] == 1500 && !proto_outputs()->pwm_us[2]);
}

static void flags_limits_and_ack(void)
{
    start(0, 0, 0);
    const BoardOutputs *out = proto_outputs();
    RX(1, 0x301, 3, 0xff, 0,0,0xff,0xff);
    CHECK(out->pwm_us[0] == 500 && out->pwm_us[1] == 2500);
    proto_tick(&inputs, 10); /* The timer has not yet latched the command. */
    expect(0, 0x302, (uint8_t[8]){0,0,255,0,0x0c,0x08});
    RX(11, 0x301, 3, 0, 0xc5,9,1,0);
    CHECK(out->pwm_us[0] == 2500 && out->pwm_us[1] == 500);
    inputs.pwm_us[0] = 2500;
    proto_tick(&inputs, 20);
    expect(1, 0x302, (uint8_t[8]){0,0,0,1,0xc4,9});
    RX(21, 0x301, 1, 10, 0xdc,5,0xdc,5);
    CHECK(out->pwm_us[0] == 0 && out->pwm_us[1] == 1500);
    RX(22, 0x301, 2, 11, 0xdc,5,0xdc,5);
    check_safe();
    RX(23, 0x301, 3, 12, 0xf4,1);
    CHECK(out->pwm_us[0] == 500 && !out->pwm_us[1]);
    RX(300, 0x301, 3, 12, 0xf4,1); /* Repeated valid seq refreshes lease. */
    proto_tick(&inputs, 599);
    CHECK(proto_enabled());
    RX(600, 0x301, 0, 13);
    check_safe();
    proto_tick(&inputs, 600);
    CHECK(sent[count - 1].data[1] == 1);
}

static void debounce_and_heartbeat(void)
{
    start(0, 0, 0);
    for (uint32_t t = 0; t <= 30; ++t) {
        inputs.switches = 0xe0;                         /* Unused inputs. */
        if (t == 1 || t == 4) inputs.switches |= 1;    /* Bounce. */
        if (t >= 7 && t < 12) inputs.switches |= 5;    /* Together at 10. */
        if (t >= 9 && t < 12) inputs.switches |= 2;    /* Too short. */
        if (t >= 11 && t < 19) inputs.switches |= 0x18;
        proto_tick(&inputs, t);
        proto_tick(&inputs, t);                        /* Repeated foreground poll. */
        if (t == 9) CHECK(count == 0);
        if (t == 10) CHECK(count == 2);
        if (t == 14) CHECK(count == 3);
        if (t == 15) CHECK(count == 4);
        if (t == 20) CHECK(count == 5);
        if (t == 22) CHECK(count == 6);
    }
    const uint8_t expected[] = {5,5,0x1d,0x18,0x18,0,0};
    CHECK(count == sizeof(expected));
    for (unsigned i = 0; i < count; ++i) {
        CHECK(sent[i].data[0] == expected[i] && sent[i].data[3] == i);
    }
    for (uint32_t i = 40; i <= 2530; i += 10) proto_tick(&inputs, i);
    CHECK(count == 257 && sent[255].data[3] == 255 && sent[256].data[3] == 0);
}

static void extension_lifetimes(void)
{
    start(0, 0, 0);
    const BoardOutputs *out = proto_outputs();
    RX(0, 0x303, 1,0,1);
    RX(0, 0x305, 2,1,1,1);
    check_safe();
    RX(1, 0x301, 3,1,0xdc,5);
    RX(2, 0x303, 2,0,1,0,0,0,0xff,0xff);
    RX(3, 0x304, 3,0,0xdc,5,0xd0,7,0xf4,1);
    RX(4, 0x305, 4,4,1,1);
    RX(5, 0x303, 99,1,0xff,0xff);
    RX(6, 0x305, 99,0,0,0,1);   /* PO masked off. */
    RX(7, 0x305, 99,5);
    RX(8, 0x305, 99,1,5);
    RX(9, 0x305, 99,0,1,2);
    RX(10, 0x305, 99,0,1,1,0,0,1);
    const uint16_t expected[] = {1500,0,500,0,2500,1500,2000,500};
    CHECK(!memcmp(expected, out->pwm_us, sizeof(expected)));
    CHECK(out->mode[0] == 4 && out->mode[1] == 1 && out->led == 1);
    RX(100, 0x301, 3,2,0xdc,5);
    proto_tick(&inputs, 301);
    CHECK(out->pwm_us[2] == 500);
    proto_tick(&inputs, 302);
    CHECK(!out->pwm_us[2] && !out->pwm_us[4] && out->pwm_us[5] == 1500);
    proto_tick(&inputs, 303);
    CHECK(!out->pwm_us[5] && !out->pwm_us[7] && out->led == 1);
    proto_tick(&inputs, 304);
    CHECK(!out->led && !out->mode[0] && !out->mode[1] && proto_enabled());
    RX(320, 0x304, 4,0,1);
    RX(400, 0x301, 3,3,1); /* Expiry precedes a simultaneous re-enable. */
    CHECK(!out->pwm_us[5] && proto_enabled());
    RX(401, 0x305, 5,2,3,1);
    RX(402, 0x301, 0,4);
    check_safe();
}

static void subscription_and_readback(void)
{
    start(0, 0, 0);
    RX(0, 0x30a, 1,3);
    expect(0, 0x30b, (uint8_t[8]){1,1,0,0,0x2f,0xff,0,3});
    RX(1, 0x301, 3,1,0xdc,5);
    RX(2, 0x303, 2,0,1);
    RX(3, 0x304, 3,0,1);
    RX(4, 0x305, 4,4,1,1);
    RX(5, 0x305, 99,1,1,1,2);
    RX(10, 0x30a, 2,8);
    RX(11, 0x30a, 3,0,1);
    CHECK(count == 1);
    inputs.levels = 0xff;
    inputs.pwm_us[7] = 1500;
    inputs.adc_valid = 3;
    inputs.adc[0] = 2048;
    inputs.adc[1] = 4095;
    proto_tick(&inputs, 50);
    expect(2, 0x306, (uint8_t[8]){2,3,4,0x81,0x14,0x0e,0,0x0f});
    expect(3, 0x307, (uint8_t[8]){0,1,0,8});
    RX(60, 0x305, 5,1,4);
    RX(99, 0x30a, 6,3);  /* Renewal preserves period phase. */
    proto_tick(&inputs, 100);
    expect(7, 0x307, (uint8_t[8]){1,2,0,0,0xff,0x0f});
    inputs.adc_valid = 0;
    proto_tick(&inputs, 150);
    expect(10, 0x307, (uint8_t[8]){2});
    proto_tick(&inputs, 1098);
    CHECK(sent[count - 1].id == 0x307);
    unsigned old = count;
    proto_tick(&inputs, 1100);
    CHECK(count == old + 1 && sent[count - 1].id == 0x302);
    RX(1101, 0x30a, 7,7);
    CHECK(proto_uart_subscribed());
    RX(1102, 0x30a, 8,0);
    CHECK(!proto_uart_subscribed());
}

static void uart_rate_and_faults(void)
{
    start(0, 0, 0);
    RX(0, 0x308, 0,1,42);
    proto_tick(&inputs, 0);
    CHECK(!reads && !writes);
    RX(1, 0x301, 1);
    RX(1, 0x308, 1,0);
    RX(1, 0x308, 2,7);
    RX(1, 0x308, 3,1,4,5);
    CHECK(!writes);
    RX(1, 0x308, 4,2,42,0);
    RX(10, 0x308, 5,1,1);
    CHECK(writes == 1 && uart_tx_size == 2 && uart_tx[0] == 42 && uart_tx[1] == 0);
    RX(11, 0x308, 6,6,1,2,3,4,5,6);
    CHECK(writes == 2 && uart_tx_size == 6 && uart_tx[5] == 6);
    RX(12, 0x30a, 7,5);
    uart_rx[0] = 0xfe;
    uart_rx_size = 1;
    proto_tick(&inputs, 12);
    expect(2, 0x309, (uint8_t[8]){0,1,0xfe});
    uart_rx_size = 6;
    proto_tick(&inputs, 21);
    CHECK(reads == 1);
    proto_tick(&inputs, 22);
    expect(4, 0x309, (uint8_t[8]){1,6,0xfe});
    block_uart = true;
    RX(23, 0x308, 7,1,42);
    block_can = true;
    inputs.faults = 0x20;
    proto_tick(&inputs, 30);
    block_can = false;
    inputs.faults = 0;
    proto_tick(&inputs, 62);
    CHECK(sent[count - 2].data[3] == 2); /* Failed enqueue did not consume heartbeat. */
    CHECK(sent[count - 1].id == 0x306 && sent[count - 1].data[7] == 0x71);
    proto_tick(&inputs, 1012);
    CHECK(!proto_uart_subscribed());
}

static void node_and_clock_wrap(void)
{
    const uint32_t origin = UINT32_MAX - 2U;
    start(15, 0xff, origin);
    RX(origin, 0x301, 3,1,1);
    check_safe();
    RX(origin, 0x3fa, 2,1);
    expect(0, 0x3fb, (uint8_t[8]){2,1,0,15,0x3f,0xff,3,1});
    RX(origin, 0x3f1, 3,2,1);
    RX(origin, 0x3f5, 3,0,0,0,3);
    RX(origin, 0x3f5, 4,0,0,0,4); /* PO3 always local. */
    CHECK(proto_outputs()->po == 3);
    inputs.switches = 31;
    for (uint32_t t = 0; t <= 10; ++t) proto_tick(&inputs, origin + t);
    expect(1, 0x3f2, (uint8_t[8]){31,0,2,0,0x0c,8});
    expect(2, 0x3f2, (uint8_t[8]){31,0,2,1,0x0c,8});
    proto_tick(&inputs, origin + 299U);
    CHECK(proto_enabled());
    proto_tick(&inputs, origin + 300U);
    check_safe();
}

int main(void)
{
    startup_and_timeout();
    flags_limits_and_ack();
    debounce_and_heartbeat();
    extension_lifetimes();
    subscription_and_readback();
    uart_rate_and_faults();
    node_and_clock_wrap();
    puts("PASS: protocol (7 suites)");
    return EXIT_SUCCESS;
}
