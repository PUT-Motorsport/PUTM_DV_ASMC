#include "IO_Task.hpp"

extern "C" void IO_Task_run(void* argument) {
    IO_Task_init();
    for(;;) {
        IO_Task_loop();
        osDelay(10);
    }
}

void IO_Task_init() {
}

void IO_Task_loop() {
}
