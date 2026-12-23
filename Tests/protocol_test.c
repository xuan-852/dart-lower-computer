#include "protocol.h"
#include "io.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static CanFrame last[16];
static unsigned sent[16], uart_bytes;
static bool fail;
static Inputs in;
static Link link;
static uint32_t now;
bool fw_can_send(const CanFrame *f)
{
    unsigned i = f->id - FW_BASE;
    assert(i >= 8 && i <= 15);
    ++sent[i];
    last[i] = *f;
    return true;
}
bool io_configure(const Profile *p) { return !fail || !p->version; }
bool fw_uart_write(const uint8_t *data, uint8_t len)
{
    uart_bytes += len;
    return data[0] == 42;
}
uint8_t fw_uart_read(uint8_t *data, uint32_t stamp)
{
    assert(stamp == now);
    data[0] = 99;
    return 1;
}
static void tick(unsigned n)
{
    while (n--)
        proto_tick(&in, &link, ++now);
}
static void send_frame(CanFrame frame)
{
    frame.id = (uint16_t)(frame.id + FW_BASE);
    proto_receive(&frame, now);
}
#define SEND(id, ...) send_frame((CanFrame){id, {__VA_ARGS__}})
#define ACK(expected, id, ...)                                                                     \
    do {                                                                                           \
        unsigned count = sent[9];                                                                  \
        SEND(id, __VA_ARGS__);                                                                     \
        assert(sent[9] == count + 1 && last[9].data[4] == (expected));                             \
    } while (0)
#define SYS(seq, op, v, arg) ACK(0, 0, 0, seq, op, v, 0x34, 0x12, arg)
#define ARM(seq, v, mask) ACK(0, 0, 1, seq, 6, v, 0x34, 0x12, mask)
static void setup(void)
{
    now = 0;
    memset(&in, 0, sizeof in);
    memset(sent, 0, sizeof sent);
    link = (Link){.mhz = 72};
    proto_init(now);
    SYS(1, 1, 0, 0);
}
static void quickstart(void)
{
    setup();
    SYS(2, 2, 1, 1);
    ACK(0, 1, 2, 1, 9, 1, 1, 7, 3, 10);
    SYS(3, 3, 1, 0);
    const uint8_t expected[] = {0x83, 3, 255, 1, 0, 0, 0x34, 0x12};
    assert(!memcmp(last[9].data, expected, 8));
    SYS(3, 3, 1, 0);
    ARM(4, 1, 0);
    SEND(0, 1, 5, 0, 1, 0x34, 0x12);
    in.raw = 0x200;
    tick(10);
    assert(last[10].data[1] == 2 && !last[10].data[3] && last[10].data[5] == 2);
    in.raw = 0;
    tick(2);
    in.raw = 0x200;
    tick(2);
    assert(!sent[11]);
    in.raw = 0;
    tick(4);
    assert(sent[11] == 1 && last[11].data[0] == 9 && last[11].data[1] == 1);
    tick(2);
    assert(last[10].data[3] == 2 && last[8].data[0] == 7);
    in.raw = 0x200;
    tick(4);
    assert(sent[11] == 2 && !last[11].data[1]);
    tick(276);
    assert(!proto_enabled() && (last[8].data[0] & 8));
    ACK(8, 0, 1, 6, 0, 1, 0x34, 0x12);
    ARM(7, 1, 0);
    assert(proto_enabled());
    link.bus_off_events = 1;
    tick(1);
    assert(!proto_enabled());
}

static void transactions(void)
{
    setup();
    ACK(5, 0, 0, 2, 2, 1, 1, 1, 2);
    SYS(2, 2, 1, 2);
    ACK(10, 1, 2, 2, 9, 1);
    ACK(2, 1, 5, 1, 8, 1, 10);
    ACK(9, 1, 3, 1, 8, 1);
    ACK(1, 1, 2, 1, 16, 1);
    ACK(0, 1, 6, 1, 0, 1, 50);
    ACK(0, 1, 6, 1, 0, 1, 50);
    ACK(3, 1, 6, 2, 0, 1, 100);
    ACK(10, 0, 0, 3, 3, 1, 0x34, 0x12);
    ACK(0, 1, 4, 2, 0, 1);
    SYS(3, 3, 1, 0);
    assert(proto_profile()->hz[0] == 50);
    ACK(3, 0, 1, 4, 6, 1, 0x34, 0x12, 2);
    ARM(4, 1, 1);
    SEND(3, 1, 1, 0, 128);
    assert(proto_outputs()->drive == 1 && proto_outputs()->value[0] == 32768);
    SYS(5, 2, 2, 1);
    assert(!proto_outputs()->drive && !proto_enabled());
    SYS(6, 4, 2, 0);
    assert(proto_profile()->version == 1);
    SYS(7, 2, 2, 1);
    ACK(0, 1, 5, 1, 0, 2, 10);
    fail = true;
    ACK(7, 0, 0, 8, 3, 2, 0x34, 0x12);
    fail = false;
    assert(!proto_profile()->version && !proto_enabled());
}

static void controls(void)
{
    setup();
    SYS(2, 2, 1, 5);
    ACK(0, 1, 3, 1, 15, 1, 1);
    ACK(0, 1, 4, 2, 0, 1);
    ACK(0, 1, 4, 3, 1, 1, 1);
    ACK(0, 1, 12, 4, 1, 1, 0, 0, 0xe8, 3);
    ACK(0, 1, 4, 5, 7, 1);
    SYS(3, 3, 1, 0);
    ARM(4, 1, 131);
    SEND(2, 0, 1, 0, 128, 0, 128, 1, 0);
    assert(!proto_outputs()->drive);
    SEND(2, 0, 1, 0, 128, 0, 128, 0x34, 0x12);
    SEND(3, 255, 1, 1, 0, 0xe9, 3);
    assert(proto_outputs()->drive == 0x8000);
    SEND(3, 255, 1, 255, 255, 0xe8, 3);
    SEND(5, 7, 1, 0, 0, 42, 0);
    assert(proto_outputs()->drive == 0x8083);
    SEND(3, 0, 1, 123, 0);
    SEND(3, 0, 1, 88, 0);
    SEND(3, 1, 2, 77, 0);
    assert(proto_outputs()->value[0] == 123);
    tick(200);
    SEND(0, 1, 5, 0, 1, 0x34, 0x12, 131);
    SEND(5, 8, 1, 0, 0, 33);
    tick(100);
    assert(proto_outputs()->drive == 128 && proto_enabled());
    SEND(0, 1, 6, 0, 1, 0x34, 0x12, 0);
    SEND(0, 1, 7, 0, 1, 0x34, 0x12, 131);
    assert(!proto_outputs()->drive);
    SEND(3, 1, 1, 123);
    assert(proto_outputs()->drive == 3);
    SEND(0, 2);
    assert(!proto_outputs()->drive && !proto_enabled());
}
static void services(void)
{
    setup();
    SYS(2, 2, 1, 3);
    ACK(0, 1, 5, 1, 14, 1, 10);
    ACK(0, 1, 5, 2, 7, 1, 20);
    ACK(0, 1, 8, 3, 0, 1, 0, 0xc2, 1);
    SYS(3, 3, 1, 0);
    ARM(4, 1, 0);
    SEND(6, 123, 1, 1, 42);
    SEND(6, 123, 1, 1, 42);
    assert(uart_bytes == 1);
    in.adc[4] = 123;
    in.adc[9] = 4095;
    tick(10);
    assert(last[12].data[0] == 1 && last[12].data[2] == 255 && last[12].data[4] == 123);
    tick(10);
    assert(last[12].data[0] == 3 && last[12].data[3] == 15 && sent[13] == 4);
    SEND(7, 1, 44, 14);
    assert(last[14].data[4] == 5 && (last[14].data[6] & 64));
    SEND(7, 4, 0);
    assert(last[14].data[4] == 2 && last[14].data[7] == 16);
    SYS(5, 5, 1, 0);
    assert(!proto_enabled() && !proto_profile()->version);
}
int main(void)
{
    quickstart();
    transactions();
    controls();
    services();
    puts("PASS: V2 wire examples, inputs, session, config, GPIO/PWM leases, ADC, UART, query");
}
