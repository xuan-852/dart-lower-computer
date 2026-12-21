#include "io.h"
#include "pwm.h"
#include "serial.h"
#include "main.h" /* Pin assignments generated from dart_down.ioc. */

extern ADC_HandleTypeDef hadc1;

enum { HIGH_Z, INPUT_UP, DRIVE_LOW, DRIVE_HIGH, ANALOG_IN };
enum { IO_COUNT = 2, NO_CHANNEL = IO_COUNT };
static const uint16_t io_pin[IO_COUNT] = {IO_A_Pin, IO_B_Pin};
static uint8_t mode[IO_COUNT];

static struct {
    uint16_t raw[IO_COUNT];
    uint8_t valid;
    uint8_t pending;
    uint8_t next;
    bool discard;
    bool calibrated;
} adc;

static void configure(GPIO_TypeDef *port, uint16_t pins, uint32_t function, uint32_t pull)
{
    GPIO_InitTypeDef cfg = {0};
    cfg.Pin = pins;
    cfg.Mode = function;
    cfg.Pull = pull;
    cfg.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(port, &cfg);
}

/* The installed bias network determines the physical state on reset.
 * Never source current from PC13..15. PO3 is outside remote control. */
#if (FW_PO_MASK & ~3U)
#error "Only PO1 and PO2 can be controlled remotely"
#endif
#if FW_PO_MASK && !defined(FW_PO_ACTIVE_LOW_MASK)
#error "Verify the installed PO circuit and define FW_PO_ACTIVE_LOW_MASK"
#endif

static void set_power(uint8_t value, bool init)
{
#if FW_PO_MASK
    static const uint16_t pins[] = {PO1_HIZ_Pin, PO2_HIZ_Pin};
    static uint8_t previous;
    if (!init && value == previous) return;
    for (unsigned i = 0; i < 2; ++i) {
        const uint8_t bit = (uint8_t)(1U << i);
        if (!(FW_PO_MASK & bit)) continue;
        const uint16_t pin = pins[i];
        const bool release = ((value ^ FW_PO_ACTIVE_LOW_MASK) & bit) != 0;
        HAL_GPIO_WritePin(GPIOC, pin, release ? GPIO_PIN_SET : GPIO_PIN_RESET);
        if (init) configure(GPIOC, pin, GPIO_MODE_OUTPUT_OD, GPIO_NOPULL);
    }
    previous = value;
#else
    (void)value;
    (void)init;
#endif
}

static void set_mode(unsigned ch, uint8_t target)
{
    const uint16_t pin = io_pin[ch];
    if (target == mode[ch]) return;
    adc.valid &= (uint8_t)~(1U << ch);
    if (adc.pending == ch) adc.discard = true;

    if (target == DRIVE_LOW || target == DRIVE_HIGH) {
        /* Preload before entering output mode. An existing output can just
         * toggle its latch, without an intervening high-impedance state. */
        HAL_GPIO_WritePin(GPIOA, pin, target == DRIVE_HIGH ? GPIO_PIN_SET : GPIO_PIN_RESET);
        if (mode[ch] != DRIVE_LOW && mode[ch] != DRIVE_HIGH) {
            configure(GPIOA, pin, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
        }
    } else {
        /* Release before changing the output latch used for F1 input pulls. */
        configure(GPIOA, pin, GPIO_MODE_ANALOG, GPIO_NOPULL);
        if (target == INPUT_UP) configure(GPIOA, pin, GPIO_MODE_INPUT, GPIO_PULLUP);
    }
    mode[ch] = target;
}

/* A conversion takes 21 us at 12 MHz. Pick up the previous result on the
 * next tick and alternate enabled channels. Never wait for EOC in the loop. */
static void sample_adc(void)
{
    if (!adc.calibrated) return;
    if (adc.pending != NO_CHANNEL) {
        if (!__HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_EOC)) {
            adc.valid = 0;
            adc.discard = true;
            return;
        }
        const uint16_t sample = (uint16_t)HAL_ADC_GetValue(&hadc1);
        if (!adc.discard) {
            adc.raw[adc.pending] = sample;
            adc.valid |= (uint8_t)(1U << adc.pending);
        }
        adc.pending = NO_CHANNEL;
    }
    if (mode[adc.next] != ANALOG_IN) adc.next ^= 1U;
    if (mode[adc.next] != ANALOG_IN) return;

    ADC_ChannelConfTypeDef cfg = {0};
    cfg.Channel = adc.next == 0 ? ADC_CHANNEL_4 : ADC_CHANNEL_5;
    cfg.Rank = ADC_REGULAR_RANK_1;
    cfg.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
    if (HAL_ADC_ConfigChannel(&hadc1, &cfg) != HAL_OK || HAL_ADC_Start(&hadc1) != HAL_OK) {
        adc.valid = 0;
        return;
    }
    adc.discard = false;
    adc.pending = adc.next;
    adc.next ^= 1U;
}

void io_init(void)
{
    /* MX_GPIO_Init has configured DI pull-ups, LED1 low and PO1..3 high-Z.
     * HAL_ADC_MspInit has set both extension pins to high impedance. */
    pwm_init();
    set_power(0, true);
    mode[0] = mode[1] = HIGH_Z;
    adc.pending = NO_CHANNEL;
    adc.valid = 0;
    adc.calibrated = HAL_ADCEx_Calibration_Start(&hadc1) == HAL_OK;
    serial_init();
}

void io_read(BoardInputs *in)
{
    static const uint16_t switches[] = {
        DI1_Pin, DI2_Pin, DI3_Pin, DI4_Pin, DI5_Pin
    };
    const uint32_t port_b = GPIOB->IDR; /* One snapshot for all five contacts. */
    in->switches = 0;
    for (unsigned i = 0; i < 5; ++i) {
        if (!(port_b & switches[i])) in->switches |= (uint8_t)(1U << i);
    }

    sample_adc();
    in->adc_valid = adc.valid;
    in->levels = (port_b & BOOT1_IN_Pin) ? 4U : 0U;
    if (LED1_GPIO_Port->ODR & LED1_Pin) in->levels |= 8U;
    for (unsigned i = 0; i < IO_COUNT; ++i) {
        in->adc[i] = (adc.valid & (1U << i)) ? adc.raw[i] : 0U;
        if (mode[i] >= INPUT_UP && mode[i] <= DRIVE_HIGH && (GPIOA->IDR & io_pin[i])) {
            in->levels |= (uint8_t)(1U << i);
        }
    }
    pwm_read(in->pwm_us);
    in->faults = serial_faults();
}

void io_apply(const BoardOutputs *out)
{
    pwm_apply(out->pwm_us);
    for (unsigned i = 0; i < IO_COUNT; ++i) set_mode(i, out->mode[i]);
    if (((LED1_GPIO_Port->ODR & LED1_Pin) != 0) != (out->led != 0)) {
        HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, out->led ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
    set_power(out->po, false);
}
