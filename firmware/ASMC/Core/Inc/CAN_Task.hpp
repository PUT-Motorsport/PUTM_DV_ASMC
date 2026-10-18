#pragma once

#include <cstdint>

extern "C" {
#include "cmsis_os.h"
#include "main.h"
}

// ============================================================================
//  Sprzęt
// ============================================================================
#define CAN_FDCAN_HANDLE hfdcan1

// ============================================================================
//  Wersja firmware (wysyłana w ASMC_Info)
// ============================================================================
#define CAN_FW_MAJOR 1u
#define CAN_FW_MINOR 0u
#define CAN_FW_PATCH 0u

#ifndef CAN_GIT_HASH
#define CAN_GIT_HASH 0u
#endif

// ============================================================================
//  API
// ============================================================================
extern "C" void CAN_Task_run(void *argument);

void CAN_Task_init();
void CAN_Task_loop();
