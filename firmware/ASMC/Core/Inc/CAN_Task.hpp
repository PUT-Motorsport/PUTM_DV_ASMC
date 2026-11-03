/**
 * @file CAN_Task.hpp
 * @brief Zadanie komunikacji CAN — nadawanie telemetrii i odbieranie komend.
 *
 * CAN_Task obsługuje magistralę FDCAN1 i realizuje:
 * - **TX**: cykliczne wysyłanie ramek ASMC_SDC (10 ms), ASMC_ChCurrent (50 ms),
 *   ASMC_ChStatus + ASMC_BoardStatus (100 ms), ASMC_Info (1000 ms).
 * - **RX** (callbacki ISR): ASMC_ChCmd, ASMC_ChLimitCfg, ASMC_DvCmd.
 *
 * Callbacki RX są wywoływane z kontekstu przerwania przez bibliotekę PUTM_EV_CAN.
 * Wszelkie operacje na danych współdzielonych używają wariantów @c _from_isr.
 */

#pragma once

#include <cstdint>

extern "C" {
#include "cmsis_os.h"
#include "main.h"
}

/** @brief Uchwyt peryferiału FDCAN używanego przez CAN_Task. */
#define CAN_FDCAN_HANDLE hfdcan1

/** @defgroup CAN_FW_VERSION Wersja firmware wysyłana w ASMC_Info
 * @{
 */
#define CAN_FW_MAJOR 1u ///< Major
#define CAN_FW_MINOR 0u ///< Minor
#define CAN_FW_PATCH 0u ///< Patch
/** @} */

#ifndef CAN_GIT_HASH
/** @brief Pierwsze 8 cyfr hasha git (wstrzykiwane przez CMake, domyślnie 0). */
#define CAN_GIT_HASH 0u
#endif

/** @brief Entry function FreeRTOS (generowana przez CubeMX jako „external"). */
extern "C" void CAN_Task_run(void *argument);

/** @brief Inicjalizacja: odczyt przyczyny resetu, init FDCAN, rejestracja callbacków RX. */
void CAN_Task_init();

/** @brief Jeden cykl zadania: wysyłanie ramek TX wg harmonogramu. */
void CAN_Task_loop();
