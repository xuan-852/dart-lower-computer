#include "serial.h"
#include "io.h"
#include "stm32f1xx_hal.h"

extern UART_HandleTypeDef huart1;

enum { FRAGMENT_SIZE = 6, FRAGMENT_MS = 5, QUEUE_SIZE = 8 };
enum { TX_DROP = 0x10, RX_DROP = 0x20 };
typedef struct {
    uint8_t len;
    uint8_t bytes[FRAGMENT_SIZE];
} Fragment;

/* TX is owned by the foreground. HAL retains the front slot until TC. */
static Fragment tx[QUEUE_SIZE];
static uint8_t tx_head, tx_count;
static bool tx_active, tx_drop;

/* RX is assembled by USART1_IRQHandler. Only short foreground operations
 * that change this queue or rearm the peripheral need a critical section. */
static volatile Fragment rx[QUEUE_SIZE], partial;
static volatile uint8_t rx_head, rx_count;
static volatile uint32_t first_ms;
static volatile bool subscribed, rx_drop;
static uint8_t octet;

static void finish_fragment(void)
{
    if (rx_count == QUEUE_SIZE) {
        rx_drop = true;
    } else {
        rx[(rx_head + rx_count) % QUEUE_SIZE] = partial;
        ++rx_count;
    }
    partial.len = 0;
}

static bool due(uint32_t now)
{
    /* An ISR can start a new fragment just after main sampled its tick. */
    return partial.len && (int32_t)(now - first_ms) >= FRAGMENT_MS;
}

static void arm_rx(void)
{
    if (HAL_UART_Receive_IT(&huart1, &octet, 1) != HAL_OK) rx_drop = true;
}

void serial_init(void)
{
    /* Keep RX idle-high when the extension header is not populated. */
    GPIO_InitTypeDef cfg = {0};
    cfg.Pin = GPIO_PIN_10;
    cfg.Mode = GPIO_MODE_INPUT;
    cfg.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &cfg);
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    arm_rx();
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart1 || uart->ErrorCode != HAL_UART_ERROR_NONE) return;
    if (subscribed) {
        const uint32_t now = HAL_GetTick();
        if (due(now)) finish_fragment();
        if (!partial.len) first_ms = now;
        partial.bytes[partial.len++] = octet;
        if (partial.len == FRAGMENT_SIZE) finish_fragment();
    }
    arm_rx();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart1) return;
    if (subscribed) rx_drop = true;
    partial.len = 0;
    if (uart->Instance->SR & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
        __HAL_UART_CLEAR_OREFLAG(uart);
    }
    /* HAL can call RxCpltCallback with an error just before terminating
     * reception on overrun. Rearm here, once HAL has finished the abort. */
    if (uart->RxState == HAL_UART_STATE_READY) arm_rx();
}

uint8_t serial_faults(void)
{
    return (uint8_t)((tx_drop ? TX_DROP : 0U) | (rx_drop ? RX_DROP : 0U));
}

uint8_t fw_uart_read(uint8_t *data, uint32_t now)
{
    uint8_t len = 0;
    const uint32_t saved = __get_PRIMASK();
    __disable_irq();
    if (due(now)) finish_fragment();
    if (rx_count) {
        len = rx[rx_head].len;
        for (unsigned i = 0; i < len; ++i) data[i] = rx[rx_head].bytes[i];
        rx_head = (uint8_t)((rx_head + 1U) % QUEUE_SIZE);
        --rx_count;
    }
    __set_PRIMASK(saved);
    return len;
}

bool fw_uart_write(const uint8_t *data, uint8_t len)
{
    if (!len || len > FRAGMENT_SIZE) return false;
    if (tx_count == QUEUE_SIZE) {
        tx_drop = true;
        return false;
    }
    Fragment *f = &tx[(tx_head + tx_count) % QUEUE_SIZE];
    f->len = len;
    for (unsigned i = 0; i < len; ++i) f->bytes[i] = data[i];
    ++tx_count;
    return true;
}

static void pump_tx(bool enabled)
{
    if (!tx_count) return;
    if (!enabled) {
        /* Clear queued fragments and stop feeding DR. Bytes already in the
         * shift/data registers can still leave the pins. No DMA is in use. */
        if (tx_active) {
            const uint32_t saved = __get_PRIMASK();
            __disable_irq();
            (void)HAL_UART_AbortTransmit(&huart1);
            __set_PRIMASK(saved);
        }
        tx_active = false;
        tx_count = 0;
        return;
    }
    if (huart1.gState != HAL_UART_STATE_READY) return;
    if (tx_active) {
        tx_active = false;
        tx_head = (uint8_t)((tx_head + 1U) % QUEUE_SIZE);
        if (--tx_count == 0) return;
    }
    const uint32_t saved = __get_PRIMASK();
    __disable_irq();
    tx_active = HAL_UART_Transmit_IT(&huart1, tx[tx_head].bytes, tx[tx_head].len) == HAL_OK;
    __set_PRIMASK(saved);
}

void io_serial_poll(bool enabled, bool want_rx, uint32_t now)
{
    if (subscribed != want_rx || due(now)) {
        const uint32_t saved = __get_PRIMASK();
        __disable_irq();
        if (subscribed != want_rx) {
            subscribed = want_rx;
            rx_count = 0;
            partial.len = 0;
        } else if (due(now)) {
            finish_fragment();
        }
        __set_PRIMASK(saved);
    }
    pump_tx(enabled);
}
