#ifndef DRONE_EARLY_INIT_H
#define DRONE_EARLY_INIT_H

#include <driver/gpio.h>

#include "config.h"

namespace
{
constexpr uint32_t LEVEL_LOW = 0U;
constexpr uint64_t ONE_BIT = 1U;

__attribute__((constructor)) void forceMotorsOffEarly()
{
    uint64_t mask = 0U;
    for (const uint8_t pin : cfg::PIN_MOTOR)
    {
        static_cast<void>(gpio_set_level(static_cast<gpio_num_t>(pin), LEVEL_LOW));
        mask |= (ONE_BIT << pin);
    }

    gpio_config_t config{};
    config.pin_bit_mask = mask;
    config.mode = GPIO_MODE_OUTPUT;
    config.pull_up_en = GPIO_PULLUP_DISABLE;
    config.pull_down_en = GPIO_PULLDOWN_ENABLE;
    config.intr_type = GPIO_INTR_DISABLE;
    static_cast<void>(gpio_config(&config));

    for (const uint8_t pin : cfg::PIN_MOTOR)
    {
        static_cast<void>(gpio_set_level(static_cast<gpio_num_t>(pin), LEVEL_LOW));
    }
}
}

#endif
