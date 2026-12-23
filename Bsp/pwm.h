#ifndef BSP_PWM_H
#define BSP_PWM_H
#include "fw_port.h"
void pwm_configure(const Profile *profile);
void pwm_write(unsigned pin, const Pin *config, uint16_t value, bool enable);
#endif
