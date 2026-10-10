#pragma once
extern "C" {
#include "cmsis_os.h"
#include "main.h"
}

void Calc_Task_init();
void Calc_Task_loop();
