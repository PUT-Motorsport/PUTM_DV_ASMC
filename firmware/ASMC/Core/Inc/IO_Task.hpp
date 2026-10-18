#pragma once

#include <cstdint>

extern "C" {
#include "cmsis_os.h"
#include "main.h"
}

// ============================================================================
//  Taktowanie
// ============================================================================
#define IO_TASK_PERIOD_MS 10u

// ============================================================================
//  API
// ============================================================================
extern "C" void IO_Task_run(void *argument);

void IO_Task_init();
void IO_Task_loop();

// Sterowanie przekaźnikiem RES bypass (wywołuje np. Calc_Task)
void io_set_res_bypass(bool on);
