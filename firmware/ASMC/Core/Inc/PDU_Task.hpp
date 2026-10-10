#pragma once
extern "C" {
#include "cmsis_os.h"
#include "main.h"
}

void PDU_Task_init();
void PDU_Task_loop();
