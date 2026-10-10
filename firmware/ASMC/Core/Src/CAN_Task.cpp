#include "CAN_Task.hpp"

extern "C" void CAN_Task_run(void* argument) {
    CAN_Task_init();
    for(;;) {
        CAN_Task_loop();
        osDelay(10);
    }
}

void CAN_Task_init() {
}

void CAN_Task_loop() {
}
