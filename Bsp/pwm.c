#include "pwm.h"
#include "stm32f1xx_hal.h"

/* CubeMX initializes PWM1 and compare preload. Both APB1 timers run at
 * HCLK (APB1 prescaler 2). Pins are disconnected during reprofiling. */
static TIM_TypeDef *const timer[2] = {TIM2, TIM3};

void pwm_configure(const Profile *profile)
{
    for (unsigned i = 0; i < 2; ++i) {
        TIM_TypeDef *t = timer[i];
        t->CCER = 0;
        t->CR1 = TIM_CR1_ARPE;
        t->PSC = HAL_RCC_GetHCLKFreq() / 1000000U - 1U;
        t->ARR = timer_period(profile->hz[i]) - 1U;
        t->CCR1 = t->CCR2 = t->CCR3 = t->CCR4 = 0;
        t->CCMR1 |= TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE;
        t->CCMR2 |= TIM_CCMR2_OC3PE | TIM_CCMR2_OC4PE;
        t->EGR = TIM_EGR_UG;
        t->SR = 0;
        t->CR1 |= TIM_CR1_CEN;
    }
}

void pwm_write(unsigned pin, const Pin *config, uint16_t value, bool enable)
{
    TIM_TypeDef *t = timer[pin / 4U];
    const unsigned ch = pin % 4U;
    const uint32_t shift = 4U * ch;
    volatile uint32_t *const ccr[] = {&t->CCR1, &t->CCR2, &t->CCR3, &t->CCR4};
    if (!enable) {
        t->CCER &= ~(3U << shift);
        /* Clear the active compare AND preload without forcing an update
         * on the other three channels. A fast re-arm cannot replay duty. */
        volatile uint32_t *mode = ch < 2 ? &t->CCMR1 : &t->CCMR2;
        const uint32_t preload = 1U << (3U + 8U * (ch % 2U));
        *mode &= ~preload;
        *ccr[ch] = 0;
        *mode |= preload;
        *ccr[ch] = 0;
        return;
    }
    const uint32_t period = t->ARR + 1U;
    const uint32_t ticks = config->option ? value : ((uint32_t)value * period + 32767U) / 65535U;
    *ccr[ch] = ticks;
    t->CCER |= (1U | ((uint32_t)config->flags << 1)) << shift;
}
