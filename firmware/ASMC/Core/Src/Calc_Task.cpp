#include "Calc_Task.hpp"
#include "iwdg.h"

extern "C" void Calc_Task_run(void* argument) {
    Calc_Task_init();
    for(;;) {
        Calc_Task_loop();
        osDelay(10);
    }
}

struct LedBlinker {
    GPIO_TypeDef* port;
    uint16_t      pin;
    uint16_t      half_period; // w tickach po 10ms
    uint16_t      count;
};

static LedBlinker leds[] = {
    { DEBUG_LED_1_GPIO_Port, DEBUG_LED_1_Pin, 25, 0 }, // 500ms
};

void Calc_Task_init() {
    for (auto& led : leds)
        HAL_GPIO_WritePin(led.port, led.pin, GPIO_PIN_RESET);
}

void Calc_Task_loop() {
    HAL_IWDG_Refresh(&hiwdg);

    for (auto& led : leds) {
        if (++led.count >= led.half_period) {
            led.count = 0;
            HAL_GPIO_TogglePin(led.port, led.pin);
        }
    }
}
