#pragma once
extern "C" {
#include "cmsis_os.h"
#include "main.h"
}

void IO_Task_init();
void IO_Task_loop();
