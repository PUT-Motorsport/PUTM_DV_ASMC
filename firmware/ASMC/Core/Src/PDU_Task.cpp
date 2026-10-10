#include "PDU_Task.hpp"

extern "C" void PDU_Task_run(void* argument) {
    PDU_Task_init();
    for(;;) {
        PDU_Task_loop();
        osDelay(10);
    }
}

void PDU_Task_init() {
}

void PDU_Task_loop() {
}
