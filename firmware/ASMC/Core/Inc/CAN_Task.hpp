#pragma once
#include <stdint.h>
extern "C" {
#include "cmsis_os.h"
#include "main.h"
}

struct CanDebug {
    uint32_t bus_off_recoveries;
    uint32_t error_passive_events;
    uint32_t tx_errors;
    uint32_t tx_count;
    uint8_t  tec;
    uint8_t  rec;
    bool     bus_off;
    bool     error_passive;
};

extern volatile CanDebug g_can_debug;

void CAN_Task_init();
void CAN_Task_loop();
