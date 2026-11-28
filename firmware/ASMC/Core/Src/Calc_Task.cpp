#include "Calc_Task.hpp"
#include "iwdg.h"
#include "ASSI.hpp"
#include "IO_Task.hpp"
#include "data.hpp"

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

    (void)assi_init();
}

void Calc_Task_loop() {
    HAL_IWDG_Refresh(&hiwdg);

    for (auto& led : leds) {
        if (++led.count >= led.half_period) {
            led.count = 0;
            HAL_GPIO_TogglePin(led.port, led.pin);
        }
    }

    const uint32_t now_ms = static_cast<uint32_t>(xTaskGetTickCount()) * portTICK_PERIOD_MS;
#ifdef ASSI_TEST
    // Sterowanie bitem assi_sig1 z ASMC_DvCmd (0x38, byte0 bit1):
    //   assi_sig1=1 (i świeża ramka) → sekwencja testowa od początku
    //   assi_sig1=0 lub brak DvCmd > IO_DV_CMD_TIMEOUT_MS → pasek zgaszony
    DvCmd cmd{};
    dv_cmd_read(cmd);
    const bool assi_on = cmd.assi_sig1 && ((now_ms - cmd.tick_ms) < IO_DV_CMD_TIMEOUT_MS);

    static bool s_prev_assi_on = false;
    if (assi_on) {
        if (!s_prev_assi_on)
            assi_test_restart();
        assi_test_update(now_ms);
    } else {
        assi_set_state(AssiState::OFF);
        assi_update(now_ms);
    }
    s_prev_assi_on = assi_on;
#else
    assi_update(now_ms);
#endif
}
