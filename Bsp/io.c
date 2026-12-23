#include "io.h"
#include "pwm.h"
#include "serial.h"
#include "main.h"
#include <string.h>

extern ADC_HandleTypeDef hadc1;
extern UART_HandleTypeDef huart1;

typedef struct {
    GPIO_TypeDef *port;
    uint16_t bit;
} Pad;
static const Pad pad[PIN_COUNT] = {
    {GPIOA, GPIO_PIN_0},  {GPIOA, GPIO_PIN_1},  {GPIOA, GPIO_PIN_2},  {GPIOA, GPIO_PIN_3},
    {GPIOA, GPIO_PIN_6},  {GPIOA, GPIO_PIN_7},  {GPIOB, GPIO_PIN_0},  {GPIOB, GPIO_PIN_1},
    {GPIOB, GPIO_PIN_2},  {GPIOB, GPIO_PIN_14}, {GPIOB, GPIO_PIN_15}, {GPIOB, GPIO_PIN_6},
    {GPIOB, GPIO_PIN_13}, {GPIOB, GPIO_PIN_7},  {GPIOA, GPIO_PIN_4},  {GPIOA, GPIO_PIN_5}};
static Outputs actual;
static uint16_t analog_mask, sample[ADC_COUNT];
static unsigned pending, next;
static bool calibrated;

static void configure(unsigned i, uint32_t mode, uint32_t pull)
{
    GPIO_InitTypeDef cfg = {0};
    cfg.Pin = pad[i].bit;
    cfg.Mode = mode;
    cfg.Pull = pull;
    cfg.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(pad[i].port, &cfg);
}

static void release_all(void)
{
    for (unsigned i = 0; i < PIN_COUNT; ++i)
        configure(i, GPIO_MODE_ANALOG, GPIO_NOPULL);
    memset(&actual, 0, sizeof actual);
    analog_mask = 0;
    pending = ADC_COUNT;
    memset(sample, 0xff, sizeof sample);
}

void io_init(void)
{
    release_all();
    calibrated = HAL_ADCEx_Calibration_Start(&hadc1) == HAL_OK;
}

bool io_configure(const Profile *profile)
{
    io_serial_poll(false, false, HAL_GetTick());
    release_all();
    pwm_configure(profile);
    (void)HAL_ADC_Stop(&hadc1);
    HAL_NVIC_DisableIRQ(USART1_IRQn);
    (void)HAL_UART_Abort(&huart1);
    if (profile->baud) {
        huart1.Init.BaudRate = profile->baud;
        if (HAL_UART_Init(&huart1) != HAL_OK) return false;
        serial_init();
        HAL_NVIC_EnableIRQ(USART1_IRQn);
    }
    for (unsigned ch = 0; ch < ADC_COUNT; ++ch) {
        if (profile->pin[adc_pin(ch)].mode == ADC_IN) analog_mask |= pin_bit(ch);
    }
    if (analog_mask && !calibrated) return false;
    for (unsigned i = 0; i < PIN_COUNT; ++i) {
        const Pin *p = &profile->pin[i];
        if (p->mode == DIGITAL_IN) {
            configure(i, GPIO_MODE_INPUT,
                      p->option == 1   ? GPIO_PULLUP
                      : p->option == 2 ? GPIO_PULLDOWN
                                       : GPIO_NOPULL);
        }
    }
    return true;
}

/* One conversion per tick, never block for EOC. F1 channel constants are
 * the channel number in SQR3. A disabled or not-yet-sampled channel is FFFF. */
static void sample_adc(void)
{
    if (!analog_mask) return;
    if (pending < ADC_COUNT) {
        if (!__HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_EOC)) {
            sample[pending] = UINT16_MAX;
            (void)HAL_ADC_Stop(&hadc1);
        } else {
            sample[pending] = (uint16_t)HAL_ADC_GetValue(&hadc1);
        }
        pending = ADC_COUNT;
    }
    while (!(analog_mask & pin_bit(next)))
        next = (next + 1U) % ADC_COUNT;
    ADC_ChannelConfTypeDef cfg = {0};
    cfg.Channel = next;
    cfg.Rank = ADC_REGULAR_RANK_1;
    cfg.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
    if (HAL_ADC_ConfigChannel(&hadc1, &cfg) == HAL_OK && HAL_ADC_Start(&hadc1) == HAL_OK)
        pending = next;
    else
        sample[next] = UINT16_MAX;
    next = (next + 1U) % ADC_COUNT;
}

void io_read(Inputs *in)
{
    const uint32_t a = GPIOA->IDR, b = GPIOB->IDR;
    in->raw = 0;
    for (unsigned i = 0; i < PIN_COUNT; ++i) {
        if ((pad[i].port == GPIOA ? a : b) & pad[i].bit) in->raw |= pin_bit(i);
    }
    sample_adc();
    memcpy(in->adc, sample, sizeof sample);
    in->faults = serial_faults();
}

void io_apply(const Profile *profile, const Outputs *out)
{
    for (unsigned i = 0; i < PIN_COUNT; ++i) {
        uint16_t bit = pin_bit(i);
        const bool was = (actual.drive & bit) != 0;
        const Pin *p = &profile->pin[i];
        if (!(out->drive & bit)) {
            if (!was) continue;
            configure(i, GPIO_MODE_ANALOG, GPIO_NOPULL);
            if (p->mode == PWM_OUT) pwm_write(i, p, 0, false);
        } else if (!was || out->value[i] != actual.value[i]) {
            if (p->mode == DIGITAL_OUT) {
                HAL_GPIO_WritePin(pad[i].port, pad[i].bit,
                                  out->value[i] ? GPIO_PIN_SET : GPIO_PIN_RESET);
                if (!was)
                    configure(i, p->option ? GPIO_MODE_OUTPUT_OD : GPIO_MODE_OUTPUT_PP,
                              GPIO_NOPULL);
            } else if (p->mode == PWM_OUT) {
                pwm_write(i, p, out->value[i], true);
                if (!was) configure(i, GPIO_MODE_AF_PP, GPIO_NOPULL);
            }
        }
    }
    actual = *out;
}
