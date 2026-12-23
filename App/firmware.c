#include "firmware.h"
#include "protocol.h"
#include "can_bus.h"
#include "io.h"
#include "stm32f1xx_hal.h"

extern CAN_HandleTypeDef hcan;

volatile BenchState bench;
static uint32_t last_sample;
static uint32_t can_attempt;
static bool can_ready;

/* All protocol transitions and outputs have one owner. IRQs only move bytes
 * or frames. Apply a disable even when a later enable is already queued. */
static void commit(uint32_t now)
{
    BoardOutputs out = *proto_outputs();
    /* LED1 is reserved for heartbeat on this branch, even during timeout. */
    out.led = (uint8_t)((now / 500U) & 1U);
    io_apply(&out);
    bench.enabled = proto_enabled();
    io_serial_poll(proto_enabled(), proto_uart_subscribed(), now);
}

void firmware_init(void)
{
    bench = (BenchState){0};
    io_init(); /* Start lock pulses independently of the CAN transceiver. */
    const uint32_t now = HAL_GetTick();
    proto_init(FW_NODE_ID, FW_PO_MASK, now);
    commit(now);
    last_sample = now - 1U;
    can_attempt = now;
    can_ready = can_bus_start(FW_NODE_ID);
}

void firmware_poll(void)
{
    const uint32_t now = HAL_GetTick();
    if (now != last_sample) {
        BoardInputs inputs;
        last_sample = now;
        io_read(&inputs);
        if (bench.samples) {
            const unsigned changed = bench.di_active ^ inputs.switches;
            for (unsigned i = 0; i < 5; ++i) {
                if (changed & (1U << i)) ++bench.di_edges[i];
            }
        }
        bench.di_active = inputs.switches;
        bench.levels = inputs.levels;
        bench.can_started = can_ready;
        ++bench.samples;
        inputs.faults |= can_bus_faults();
        proto_tick(&inputs, now);
        commit(now);
    }

    if (!can_ready) {
        /* A missing recessive bus may time out HAL_CAN_Start at power-up. */
        if (now - can_attempt >= 500U) {
            can_attempt = now;
            can_ready = HAL_CAN_Init(&hcan) == HAL_OK && can_bus_start(FW_NODE_ID);
        }
        return;
    }

    CanFrame frame;
    for (unsigned i = 0; i < 8U && can_bus_read(&frame, now); ++i) {
        if (frame.id == 0x301U + FW_NODE_ID * 16U) {
            ++bench.rx_301; /* Transport count, before application validation. */
            bench.last_seq = frame.data[1];
            bench.last_301_ms = now;
        }
        proto_receive(&frame, now);
        commit(now);
    }
    can_bus_poll(now);
}
