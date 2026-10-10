#pragma once
extern "C" {
#include "cmsis_os.h"
#include "main.h"
}

void CAN_Task_init();
void CAN_Task_loop();
