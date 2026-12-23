#include "can_bus.h"
#include "stm32f1xx_hal.h"

extern CAN_HandleTypeDef hcan;

/* FIFO0 ISR -> foreground only. TX queues have a single foreground owner. */
enum { RX_COUNT = 16, TX_COUNT = 8, RX_MAX_MS = 10, TX_MAX_MS = 20, CAN_LOST = 0x40 };
typedef struct {
    CanFrame frame;
    uint32_t time;
} TimedFrame;

typedef struct {
    TimedFrame item[TX_COUNT];
    uint8_t head, count;
} TxQueue;

static TimedFrame rx[RX_COUNT];
static volatile uint8_t rx_head, rx_tail;
static volatile uint8_t faults;
static TxQueue status_tx, other_tx;
static uint32_t started[3];
static uint16_t base_id;
static bool online;
volatile CanDiagnostics can_diag;

uint8_t can_bus_faults(void)
{
    return faults;
}

bool can_bus_start(uint8_t node)
{
    /* Two exact 32-bit matches per bank. STDID starts at bit 21,
     * IDE and RTR are both zero. There is no wildcard for adjacent IDs. */
    static const uint8_t ids[][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}};
    CAN_FilterTypeDef f = {0};
    online = false;
    if (node > 15U) return false;
    base_id = (uint16_t)(0x400U + 16U * node);
    f.FilterMode = CAN_FILTERMODE_IDLIST;
    f.FilterScale = CAN_FILTERSCALE_32BIT;
    f.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    f.FilterActivation = ENABLE;
    f.SlaveStartFilterBank = 14;
    for (unsigned i = 0; i < sizeof(ids) / sizeof(ids[0]); ++i) {
        f.FilterBank = i;
        f.FilterIdHigh = ((uint32_t)base_id + ids[i][0]) << 5;
        f.FilterMaskIdHigh = ((uint32_t)base_id + ids[i][1]) << 5;
        if (HAL_CAN_ConfigFilter(&hcan, &f) != HAL_OK) return false;
    }
    if (HAL_CAN_Start(&hcan) != HAL_OK) return false;
    if (HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING |
                                    CAN_IT_RX_FIFO0_OVERRUN) != HAL_OK) return false;
    online = true;
    return true;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can)
{
    CAN_RxHeaderTypeDef hdr;
    CanFrame f;
    if (can != &hcan) return;
    if (HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &hdr, f.data) != HAL_OK) {
        ++can_diag.rx_dropped;
        faults = CAN_LOST;
        return;
    }
    if (hdr.IDE != CAN_ID_STD || hdr.RTR != CAN_RTR_DATA || hdr.DLC != 8U) {
        ++can_diag.rx_rejected;
        return;
    }
    ++can_diag.rx_frames;
    const uint8_t head = rx_head;
    const uint8_t next = (uint8_t)((head + 1U) % RX_COUNT);
    if (next == rx_tail) {
        ++can_diag.rx_dropped;
        faults = CAN_LOST;
        return;
    }
    f.id = (uint16_t)hdr.StdId;
    rx[head].frame = f;
    rx[head].time = HAL_GetTick();
    __DMB();
    rx_head = next;
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *can)
{
    if (can == &hcan) {
        ++can_diag.hal_errors;
        faults = CAN_LOST;
    }
}

bool can_bus_read(CanFrame *frame, uint32_t now)
{
    const uint8_t limit = rx_head;
    __DMB();
    while (rx_tail != limit) {
        const uint8_t tail = rx_tail;
        uint32_t age = now - rx[tail].time;
        /* A SysTick between the caller's snapshot and the ISR: defer one poll. */
        if (age > UINT32_MAX / 2U) return false;
        if (age < RX_MAX_MS) *frame = rx[tail].frame;
        __DMB();
        rx_tail = (uint8_t)((tail + 1U) % RX_COUNT);
        if (age < RX_MAX_MS) return true;
        /* A stalled foreground must not replay old enable commands. */
        ++can_diag.rx_expired;
        faults = CAN_LOST;
    }
    return false;
}

bool fw_can_send(const CanFrame *frame)
{
    TxQueue *q = (frame->id == base_id + 8U || frame->id == base_id + 9U) ? &status_tx : &other_tx;
    if (!online || q->count == TX_COUNT) {
        ++can_diag.tx_dropped;
        faults = CAN_LOST;
        return false;
    }
    TimedFrame *slot = &q->item[(q->head + q->count) % TX_COUNT];
    slot->frame = *frame;
    slot->time = HAL_GetTick();
    ++q->count;
    return true;
}

void can_bus_poll(uint32_t now)
{
    if (!online) return;
    const uint32_t esr = hcan.Instance->ESR;
    const uint8_t off = (esr & CAN_ESR_BOFF) != 0U;
    if (off && !can_diag.bus_off) {
        ++can_diag.bus_off_events;
        faults = CAN_LOST;
    }
    can_diag.bus_off = off;
    can_diag.esr = esr;
    can_diag.tec = (uint8_t)(esr >> 16);
    can_diag.rec = (uint8_t)(esr >> 24);
    /* An unplugged bus cannot ACK. Do not leave stale states retransmitting
     * indefinitely or flush an old stream of switch edges on reconnect. */
    for (unsigned i = 0; i < 3; ++i) {
        const uint32_t bit = 1UL << i;
        if (now - started[i] >= TX_MAX_MS && HAL_CAN_IsTxMessagePending(&hcan, bit)) {
            (void)HAL_CAN_AbortTxRequest(&hcan, bit);
            started[i] = now;
            ++can_diag.abort_requests;
            faults = CAN_LOST;
        }
    }
    while (status_tx.count || other_tx.count) {
        TxQueue *q = status_tx.count ? &status_tx : &other_tx;
        TimedFrame *slot = &q->item[q->head];
        uint32_t age = now - slot->time;
        if (age > UINT32_MAX / 2U) break;
        if (age < TX_MAX_MS) {
            if (!HAL_CAN_GetTxMailboxesFreeLevel(&hcan)) break;
            CAN_TxHeaderTypeDef hdr = {0};
            uint32_t mailbox;
            hdr.StdId = slot->frame.id;
            hdr.IDE = CAN_ID_STD;
            hdr.RTR = CAN_RTR_DATA;
            hdr.DLC = 8;
            if (HAL_CAN_AddTxMessage(&hcan, &hdr, slot->frame.data, &mailbox) != HAL_OK) {
                ++can_diag.tx_errors;
                faults = CAN_LOST;
                break;
            }
            ++can_diag.tx_submitted;
            for (unsigned i = 0; i < 3; ++i) {
                if (mailbox == (1UL << i)) started[i] = slot->time;
            }
        } else {
            ++can_diag.tx_dropped;
            faults = CAN_LOST;
        }
        q->head = (uint8_t)((q->head + 1U) % TX_COUNT);
        --q->count;
    }
}
