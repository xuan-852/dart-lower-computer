#ifndef BSP_PWM_H
#define BSP_PWM_H

#include <stdint.h>

/* TIM2_CH1..4, then TIM3_CH1..4. Units are us, zero holds a pin low. */
void pwm_init(void);
void pwm_apply(const uint16_t us[8]);
void pwm_read(uint16_t us[8]);

#endif
