#include "Calc_Task.hpp"

extern "C" void Calc_Task_run(void* argument) {
    Calc_Task_init();
    for(;;) {
        Calc_Task_loop();
        osDelay(10);
    }
}

void Calc_Task_init() {
}

void Calc_Task_loop() {
}
