#include "pwm.h"
#include "fw_port.h"
#include "stm32f1xx_hal.h"

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;

/* CubeMX owns pins, clocks and PWM1 mode. This module owns CCxE, UDIS,
 * the compare preload registers and UIF. No update IRQ or DMA is used. */
typedef struct {
    TIM_TypeDef *timer;
    uint16_t staged[4];
    uint16_t active[4];
} PwmBank;

static PwmBank banks[2];

static void start(PwmBank *bank, TIM_TypeDef *tim, uint16_t first_us)
{
    bank->timer = tim;
    CLEAR_BIT(tim->CR1, TIM_CR1_CEN | TIM_CR1_UDIS);
    CLEAR_BIT(tim->CCER, TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E);
    SET_BIT(tim->CCMR1, TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE);
    SET_BIT(tim->CCMR2, TIM_CCMR2_OC3PE | TIM_CCMR2_OC4PE);

    /* Start with all outputs inactive. The first rollover at +1 us
     * starts the first full pulse, with no partial pulse during setup. */
    tim->CCR1 = 0;
    tim->CCR2 = 0;
    tim->CCR3 = 0;
    tim->CCR4 = 0;
    tim->EGR = TIM_EGR_UG;
    tim->CNT = tim->ARR;
    tim->SR = 0;
    for (unsigned i = 0; i < 4; ++i) {
        bank->active[i] = 0;
        bank->staged[i] = 0;
    }
    bank->staged[0] = first_us;
    tim->CCR1 = first_us;
    SET_BIT(tim->CCER, TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E);
    SET_BIT(tim->CR1, TIM_CR1_CEN);
}

void pwm_init(void)
{
    start(&banks[0], htim2.Instance, FW_LOCK_US);
    start(&banks[1], htim3.Instance, 0);
}

/* Reading CCR gives the preload, so only promote staged values after a
 * hardware update. No other writer can change these values in an ISR. */
static void sync_period(PwmBank *bank)
{
    if (bank->timer->SR & TIM_SR_UIF) {
        bank->timer->SR = ~TIM_SR_UIF;
        for (unsigned i = 0; i < 4; ++i) bank->active[i] = bank->staged[i];
    }
}

static void stage(PwmBank *bank, const uint16_t *us)
{
    TIM_TypeDef *tim = bank->timer;
    if (us[0] == bank->staged[0] && us[1] == bank->staged[1] &&
        us[2] == bank->staged[2] && us[3] == bank->staged[3]) return;

    /* Briefly inhibit shadow transfers, never the counter. A rollover
     * during the write keeps all four channels on their previous values. */
    const uint32_t saved = __get_PRIMASK();
    __disable_irq();
    SET_BIT(tim->CR1, TIM_CR1_UDIS);
    sync_period(bank);
    tim->CCR1 = us[0];
    tim->CCR2 = us[1];
    tim->CCR3 = us[2];
    tim->CCR4 = us[3];
    CLEAR_BIT(tim->CR1, TIM_CR1_UDIS);
    __set_PRIMASK(saved);
    for (unsigned i = 0; i < 4; ++i) bank->staged[i] = us[i];
}

void pwm_apply(const uint16_t us[8])
{
    stage(&banks[0], us);
    stage(&banks[1], us + 4);
}

void pwm_read(uint16_t us[8])
{
    for (unsigned i = 0; i < 2; ++i) {
        sync_period(&banks[i]);
        for (unsigned j = 0; j < 4; ++j) us[4 * i + j] = banks[i].active[j];
    }
}
