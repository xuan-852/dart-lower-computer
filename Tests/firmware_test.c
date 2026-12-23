#include "main.h"
#include "pwm.h"
#include "firmware.h"
#include "io.h"
#include "can_bus.h"
#include <assert.h>
#include <stdio.h>

CAN_HandleTypeDef hcan;
volatile uint32_t clock_hz;
volatile CanDiagnostics can_diag;
static uint32_t now;
static unsigned starts, samples, queued, acks;
static CanFrame rx[8];
static Outputs actual;
static int led;
static bool saw_stop;

uint32_t HAL_GetTick(void) { return now; }
uint32_t HAL_RCC_GetHCLKFreq(void) { return 72000000; }
void HAL_GPIO_WritePin(int port, int pin, int state)
{
    assert(!port && pin);
    led = state;
}
HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef *can)
{
    assert(can == &hcan);
    return HAL_OK;
}
void io_init(void) {}
bool io_configure(const Profile *p)
{
    (void)p;
    return true;
}
void io_read(Inputs *in)
{
    *in = (Inputs){0};
    ++samples;
}
void io_apply(const Profile *profile, const Outputs *o)
{
    (void)profile;
    if (actual.drive && !o->drive) saw_stop = true;
    actual = *o;
}
void io_serial_poll(bool enabled, bool want, uint32_t t) { assert(!enabled && !want && t == now); }
bool fw_uart_write(const uint8_t *d, uint8_t len)
{
    (void)d;
    (void)len;
    return true;
}
uint8_t fw_uart_read(uint8_t *d, uint32_t t)
{
    (void)d;
    (void)t;
    return 0;
}
bool can_bus_start(uint8_t node)
{
    assert(node == FW_NODE_ID);
    return ++starts > 1;
}
bool can_bus_read(CanFrame *f, uint32_t t)
{
    assert(t == now);
    if (!queued) return false;
    *f = rx[--queued];
    return true;
}
void can_bus_poll(uint32_t t) { assert(t == now); }
uint8_t can_bus_faults(void) { return 0; }
bool fw_can_send(const CanFrame *f)
{
    if (f->id == FW_BASE + 9) {
        assert(!f->data[4]);
        ++acks;
    }
    return true;
}
static void run(unsigned ticks)
{
    while (ticks--) {
        ++now;
        firmware_poll();
        unsigned before = samples;
        firmware_poll();
        assert(before == samples);
    }
}
TIM_TypeDef test_timers[2];
static void pwm_test(void)
{
    Profile profile = {.hz = {50, 20000}};
    Pin config = {.mode = PWM_OUT};
    pwm_configure(&profile);
    assert(TIM2->PSC == 71 && TIM2->ARR == 19999 && TIM3->ARR == 49);
    pwm_write(0, &config, 32768, true);
    pwm_write(1, &config, 65535, true);
    pwm_write(7, &config, 0, true);
    assert(TIM2->CCR1 == 10000 && TIM2->CCR2 == 20000 && TIM2->CCER == 17);
    assert(TIM3->CCR4 == 0 && TIM3->CCER == 4096);
    pwm_write(0, &config, 0, false);
    assert(TIM2->CCR1 == 0 && TIM2->CCR2 == 20000 && TIM2->CCER == 16);
    assert((TIM2->CCMR1 & 2056) == 2056);
    config.option = 1;
    config.flags = 1;
    pwm_write(0, &config, 1200, true);
    assert(TIM2->CCR1 == 1200 && TIM2->CCER == 19);
}
int main(void)
{
    pwm_test();
    now = UINT32_MAX - 560U;
    firmware_init();
    run(499);
    assert(starts == 1 && !actual.drive && clock_hz == 72000000);
    run(2);
    assert(starts == 2 && bench.can_started);
    rx[5] = (CanFrame){FW_BASE, {0, 1, 1, 0, 1}};
    rx[4] = (CanFrame){FW_BASE, {0, 2, 2, 1, 1, 0, 1}};
    rx[3] = (CanFrame){FW_BASE + 1, {3, 1, 9, 1}};
    rx[2] = (CanFrame){FW_BASE, {0, 3, 3, 1, 1}};
    rx[1] = (CanFrame){FW_BASE, {1, 4, 6, 1, 1}};
    rx[0] = (CanFrame){FW_BASE + 2, {0, 1, 0, 2, 0, 2, 1}};
    queued = 6;
    firmware_poll();
    assert(acks == 5 && bench.enabled && bench.received == 6 && actual.drive == 512);
    run(299);
    assert(actual.drive);
    run(1);
    assert(!actual.drive && !bench.enabled && saw_stop);
    run(260);
    assert(led == 1 && bench.samples == samples);
    puts("PASS: V2 firmware scheduler, CAN startup retry, tick wrap, disable and LED");
}
