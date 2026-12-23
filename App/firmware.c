#include "firmware.h"
#include "protocol.h"
#include "can_bus.h"
#include "io.h"
#include "main.h"

extern CAN_HandleTypeDef hcan;
extern volatile uint32_t clock_hz;
volatile BenchState bench;
static uint32_t last_sample, attempt;
static bool started;

static void apply(uint32_t now)
{
    const Profile *p = proto_profile();
    const Outputs *out = proto_outputs();
    io_apply(p, out);
    io_serial_poll(proto_enabled() && p->baud, p->baud != 0U, now);
    bench.version = p->version;
    bench.enabled = proto_enabled();
    bench.drive = out->drive;
}

void firmware_init(void)
{
    clock_hz = HAL_RCC_GetHCLKFreq();
    io_init();
    attempt = HAL_GetTick();
    proto_init(attempt);
    last_sample = attempt - 1U;
    started = can_bus_start(FW_NODE_ID);
}

void firmware_poll(void)
{
    uint32_t now = HAL_GetTick();
    if (now != last_sample) {
        last_sample = now;
        Inputs in;
        io_read(&in);
        in.faults |= can_bus_faults();
        const Link link = {can_diag.tec, can_diag.rec, (uint8_t)(clock_hz / 1000000U),
                           can_diag.bus_off_events, can_diag.bus_off != 0};
        proto_tick(&in, &link, now);
        apply(now);
        bench.raw = in.raw;
        bench.can_started = started;
        ++bench.samples;
        HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin,
                          (now / 500U) & 1U ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
    if (!started) {
        if (now - attempt >= 500U) {
            attempt = now;
            started = HAL_CAN_Init(&hcan) == HAL_OK && can_bus_start(FW_NODE_ID);
        }
        return;
    }
    CanFrame f;
    for (unsigned i = 0; i < 8 && can_bus_read(&f, now); ++i) {
        ++bench.received;
        proto_receive(&f, now);
        apply(now);
        now = HAL_GetTick();
    }
    can_bus_poll(now);
}
