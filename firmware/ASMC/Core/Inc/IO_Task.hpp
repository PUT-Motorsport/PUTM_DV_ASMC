/**
 * @file IO_Task.hpp
 * @brief Zadanie wejść/wyjść: SDC, RES bypass, ASSI, buzzer oraz logika trybu DV.
 *
 * IO_Task wykonuje się co @ref IO_TASK_PERIOD_MS ms i odpowiada za:
 * - odczyt pinów AS_SENSE / RES_SENSE i aktualizację @ref SdcData,
 * - sterowanie przekaźnikiem RES bypass,
 * - sterowanie sygnałami ASSI_SIG1/SIG2 i buzzerem,
 * - wymuszanie stanu kanałów PDU w zależności od trybu DV.
 *
 * @par Logika trybu DV
 * Tryb pochodzi z ramki CAN ASMC_DvCmd, chronionej timeoutem @ref IO_DV_CMD_TIMEOUT_MS:
 * - **non-DV** (brak DvCmd lub dv_mode=0): wszystkie kanały DV wyłączone,
 *   RES bypass ON, ASSI/buzzer OFF.
 * - **DV** (dv_mode=1, ramka świeża): kanały PDU sterowane przez ASMC_ChCmd,
 *   RES bypass i sygnały wg DvCmd.
 */

#pragma once

#include <cstdint>

extern "C" {
#include "cmsis_os.h"
#include "main.h"
}

/** @brief Okres cyklu IO_Task [ms]. */
#define IO_TASK_PERIOD_MS 10u

/**
 * @brief Czas braku ramki ASMC_DvCmd po którym IO_Task przechodzi do stanu non-DV [ms].
 *
 * Zapobiega zablokowanemu trybowi DV gdy HOST przestaje nadawać.
 */
#define IO_DV_CMD_TIMEOUT_MS 500u

/** @brief Entry function FreeRTOS (generowana przez CubeMX jako „external"). */
extern "C" void IO_Task_run(void *argument);

/** @brief Inicjalizacja — ustawia bezpieczny stan startowy (non-DV). */
void IO_Task_init();

/** @brief Jeden cykl zadania; czas pobierany z FreeRTOS tick counter. */
void IO_Task_loop();
