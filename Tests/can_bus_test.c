/* Host only. The real CAN driver is linked unmodified against Tests/hal_stub. */
#include "stm32f1xx_hal.h"
#include "can_bus.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static CAN_TypeDef registers;
CAN_HandleTypeDef hcan = {.Instance = &registers};
static CAN_FilterTypeDef filters[14];
static CAN_RxHeaderTypeDef rx;
static uint8_t payload[8];
static CanFrame tx[32];
static uint32_t now, notifications, rx_count, pending, aborted;
static unsigned sent;
static bool started, busy;

uint32_t HAL_GetTick(void) { return now; }

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *can, const CAN_FilterTypeDef *f)
{
    assert(can == &hcan && f->FilterBank < 14);
    filters[f->FilterBank] = *f;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *can)
{
    assert(can == &hcan);
    started = true;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *can, uint32_t flags)
{
    assert(can == &hcan);
    notifications |= flags;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *can, uint32_t fifo,
                                       CAN_RxHeaderTypeDef *header, uint8_t *data)
{
    assert(can == &hcan && fifo == CAN_RX_FIFO0);
    if (!rx_count) return HAL_ERROR;
    --rx_count;
    *header = rx;
    memcpy(data, payload, 8);
    return HAL_OK;
}

uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *can)
{
    assert(can == &hcan);
    return 3U - (pending & 1U) - ((pending >> 1) & 1U) - ((pending >> 2) & 1U);
}

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can, const CAN_TxHeaderTypeDef *h,
                                       const uint8_t *data, uint32_t *mailbox)
{
    assert(HAL_CAN_GetTxMailboxesFreeLevel(can) > 0);
    assert(h->IDE == CAN_ID_STD && h->RTR == CAN_RTR_DATA && h->DLC == 8);
    assert(!h->TransmitGlobalTime && h->StdId <= 0x7ff && sent < 32);
    if (busy) return HAL_BUSY;
    *mailbox = 1;
    while (pending & *mailbox) *mailbox <<= 1;
    pending |= *mailbox;
    tx[sent].id = (uint16_t)h->StdId;
    memcpy(tx[sent++].data, data, 8);
    return HAL_OK;
}

uint32_t HAL_CAN_IsTxMessagePending(const CAN_HandleTypeDef *can, uint32_t mask)
{
    assert(can == &hcan);
    return (pending & mask) != 0;
}

HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *can, uint32_t mask)
{
    assert(can == &hcan);
    aborted |= pending & mask;
    pending &= ~mask;
    return HAL_OK;
}

static void check_filter(uint8_t node)
{
    unsigned matched = 0;
    const uint32_t base = 0x300U + 16U * node;
    for (unsigned i = 0; i < 14; ++i) {
        const CAN_FilterTypeDef *f = &filters[i];
        if (!f->FilterActivation) continue;
        assert(f->FilterFIFOAssignment == CAN_FILTER_FIFO0);
        assert(f->FilterMode == CAN_FILTERMODE_IDLIST);
        assert(f->FilterScale == CAN_FILTERSCALE_32BIT);
        assert(f->FilterIdLow == 0 && f->FilterMaskIdLow == 0);
        const uint32_t codes[] = {f->FilterIdHigh, f->FilterMaskIdHigh};
        for (unsigned j = 0; j < 2; ++j) {
            /* Standard ID left aligned, all IDE/RTR/extension bits clear. */
            assert((codes[j] & 31U) == 0 && (codes[j] >> 9) == (base >> 4));
            matched |= 1U << ((codes[j] >> 5) & 15U);
        }
    }
    assert(matched == 0x053aU); /* 1, 3, 4, 5, 8, A */
}

/* Bypass hardware filtering deliberately to exercise the ISR checks. */
static void inject(uint32_t ide, uint32_t rtr, uint32_t dlc, uint8_t tag)
{
    rx = (CAN_RxHeaderTypeDef){.StdId = 0x311, .IDE = ide, .RTR = rtr, .DLC = dlc};
    payload[0] = tag;
    payload[7] = (uint8_t)(tag + 1U);
    rx_count = 1;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan);
    assert(!rx_count);
}

static void check_rx(void)
{
    CanFrame frame;
    now = UINT32_MAX - 5U;
    inject(CAN_ID_EXT, 0, 8, 1);
    inject(0, CAN_RTR_REMOTE, 8, 2);
    inject(0, 0, 7, 3);
    inject(0, 0, 9, 4);
    assert(!can_bus_read(&frame, now));
    inject(0, 0, 8, 5);
    assert(!can_bus_read(&frame, now - 1)); /* SysTick after snapshot. */
    now += 9;
    assert(can_bus_read(&frame, now));
    assert(frame.id == 0x311 && frame.data[0] == 5 && frame.data[7] == 6);
    assert(!can_bus_read(&frame, now) && !can_bus_faults());
    inject(0, 0, 8, 6);
    now += 10;
    inject(0, 0, 8, 7);
    assert(can_bus_read(&frame, now) && frame.data[0] == 7);
    assert(can_bus_faults() == 0x40 && !can_bus_read(&frame, now));

    for (uint8_t i = 0; i < 20; ++i) inject(0, 0, 8, i);
    for (unsigned i = 0; i < 15; ++i)
        assert(can_bus_read(&frame, now) && frame.data[0] == i);
    assert(!can_bus_read(&frame, now));
}

static bool enqueue(uint16_t id, uint8_t tag)
{
    return fw_can_send(&(CanFrame){id, {tag}});
}

static void check_tx(void)
{
    /* Saturate the low-priority queue. The status queue must remain usable. */
    now = UINT32_MAX - 10U;
    for (uint8_t i = 0; i < 8; ++i) assert(enqueue(0x319, i));
    assert(!enqueue(0x319, 8));
    assert(enqueue(0x312, 12) && enqueue(0x312, 13));
    can_bus_poll(now - 1U);
    assert(!sent);
    busy = true;
    can_bus_poll(now);
    assert(!sent);
    busy = false;
    can_bus_poll(now);
    assert(sent == 3 && pending == 7);
    assert(tx[0].id == 0x312 && tx[0].data[0] == 12);
    assert(tx[1].id == 0x312 && tx[1].data[0] == 13);
    assert(tx[2].id == 0x319 && tx[2].data[0] == 0);
    now += 19;
    assert(enqueue(0x312, 14));
    can_bus_poll(now);
    assert(sent == 3 && !aborted);
    ++now;
    can_bus_poll(now); /* Abort stale mailboxes, prune old queue, send fresh status. */
    assert(aborted == 7 && sent == 4 && pending == 1);
    assert(tx[3].id == 0x312 && tx[3].data[0] == 14);
    pending = 0; /* Successful hardware completion. */
    can_bus_poll(++now);
    assert(sent == 4 && can_bus_faults() == 0x40);
}

int main(void)
{
    assert(!can_bus_start(16) && !started);
    assert(can_bus_start(1) && started);
    assert(notifications == (CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN));
    check_filter(1);
    check_rx();
    check_tx();
    assert(can_diag.rx_rejected == 4 && can_diag.rx_expired == 1 && can_diag.rx_dropped == 5);
    assert(can_diag.tx_submitted == sent && can_diag.abort_requests == 3);
    registers.ESR = 0x12030004U;
    can_bus_poll(++now);
    can_bus_poll(++now);
    assert(can_diag.tec == 3 && can_diag.rec == 18 && can_diag.bus_off_events == 1);
    registers.ESR = 0;
    can_bus_poll(++now);
    assert(!can_diag.bus_off && can_diag.bus_off_events == 1);
    puts("PASS: CAN transport (filters, RX, TX, expiry and priority)");
    return 0;
}
