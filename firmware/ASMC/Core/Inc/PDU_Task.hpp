/**
 * @file PDU_Task.hpp
 * @brief Zadanie PDU — sterowanie dwoma układami BTS72220-4ESA przez SPI1.
 *
 * @par Mapowanie kanałów
 * | Indeks | Nazwa   | IC  | OUT | R_DS  | I_nom | k_ILIS (high/low) |
 * |--------|---------|-----|-----|-------|-------|-------------------|
 * | 0      | ODRIVE1 | IC0 | 0   | 5.5 mΩ | 7 A  | 5500 / 1830       |
 * | 1      | ODRIVE2 | IC0 | 1   | 13.5 mΩ | 4 A | 2500 / 830        |
 * | 2      | ODRIVE3 | IC0 | 2   | 13.5 mΩ | 4 A | 2500 / 830        |
 * | 3      | ODRIVE4 | IC0 | 3   | 5.5 mΩ | 7 A  | 5500 / 1830       |
 * | 4      | LIDAR   | IC1 | 0   | 5.5 mΩ | 7 A  | 5500 / 1830       |
 * | 5      | ASSI    | IC1 | 1   | 13.5 mΩ | 4 A | 2500 / 830        |
 * | 6      | EBS     | IC1 | 2   | 13.5 mΩ | 4 A | 2500 / 830        |
 * | 7      | RES     | IC1 | 3   | 5.5 mΩ | 7 A  | 5500 / 1830       |
 *
 * @par Maszyna stanów kanału
 * @code
 *   OFF ──żądanie──> ON ──awaria──> RETRY ──po przerwie──> ON
 *    ^                │                │
 *    └──brak żądania──┘                └──za dużo prób──> LATCHED
 * @endcode
 * Stan LATCHED wymaga jawnego `reset_latch` przez @ref pdu_request_reset_latch.
 *
 * @note Wartości oznaczone „DO USTALENIA" należy zweryfikować z rzeczywistymi
 *       obciążeniami przed jazdą.
 */

#pragma once

#include <cstdint>

extern "C" {
#include "main.h"
}

/** @defgroup PDU_HW Konfiguracja sprzętowa
 * Nazwy pinów zgodne z CubeMX / etykietami w pliku .ioc.
 * @{
 */
#define PDU_SPI_HANDLE          hspi1          ///< Uchwyt SPI
#define PDU_IC0_CS_PORT         SPI1_CSN1_GPIO_Port ///< CS IC0
#define PDU_IC0_CS_PIN          SPI1_CSN1_Pin
#define PDU_IC1_CS_PORT         SPI1_CSN2_GPIO_Port ///< CS IC1
#define PDU_IC1_CS_PIN          SPI1_CSN2_Pin
#define PDU_IC0_LHI_PORT        LHI0_GPIO_Port ///< LHI IC0
#define PDU_IC0_LHI_PIN         LHI0_Pin
#define PDU_IC1_LHI_PORT        LHI1_GPIO_Port ///< LHI IC1
#define PDU_IC1_LHI_PIN         LHI1_Pin
#define PDU_IC0_ADC_HANDLE      hadc1          ///< ADC dla IS0 (IC0)
#define PDU_IC1_ADC_HANDLE      hadc2          ///< ADC dla IS1 (IC1)
#define PDU_ADC_VREF_MV         3300u          ///< Napięcie referencyjne ADC [mV]
#define PDU_ADC_MAX_COUNT       4095u          ///< Maksymalna wartość ADC (12-bit)
/** @} */

/** @defgroup PDU_TIMING Taktowanie zadania
 * @{
 */
#define PDU_TASK_PERIOD_MS      10u  ///< Okres cyklu PDU_Task [ms]
#define PDU_DIAG_PERIOD_MS      50u  ///< Okres odczytu WRNDIAG/ERRDIAG [ms]
/** @} */

/** @defgroup PDU_CURRENT Pomiar prądu
 * Pomiar przez pin IS układu BTS72220. Każdy kanał mierzony co 4 cykle.
 * @{
 */
#define PDU_RSENSE_OHM          1200u  ///< Rezystor pomiarowy na IS [Ω]
#define PDU_IS_AUTO_OFFSET      1      ///< 1 = mierz offset ADC przy starcie
#define PDU_IS_OFFSET_MAX_MV    200u   ///< Wyższy offset uznawany za błąd pomiaru [mV]
#define PDU_KILIS_CH03_HIGH     5500u  ///< k_ILIS dla kan. 0,3 przy KRC=0
#define PDU_KILIS_CH03_LOW      1830u  ///< k_ILIS dla kan. 0,3 przy KRC=1
#define PDU_KILIS_CH12_HIGH     2500u  ///< k_ILIS dla kan. 1,2 przy KRC=0
#define PDU_KILIS_CH12_LOW      830u   ///< k_ILIS dla kan. 1,2 przy KRC=1
/** @} */

/** @defgroup PDU_IC_CFG Maski konfiguracji układów BTS72220
 * Bit n odpowiada kanałowi n w układzie IC.
 * @{
 */
#define PDU_IC0_KRC_LOW_MASK    0x0u  ///< IC0: maska niskiego zakresu k_ILIS
#define PDU_IC1_KRC_LOW_MASK    0x0u  ///< IC1: maska niskiego zakresu k_ILIS
#define PDU_IC0_OCR_LOW_MASK    0x0u  ///< IC0: maska niższego progu przeciążenia
#define PDU_IC1_OCR_LOW_MASK    0x0u  ///< IC1: maska niższego progu przeciążenia
#define PDU_IC0_RCD_LATCH_MASK  0x0u  ///< IC0: maska trybu zatrzaskowego (bez auto-restart)
#define PDU_IC1_RCD_LATCH_MASK  0x0u  ///< IC1: maska trybu zatrzaskowego (bez auto-restart)
/** @} */

/** @defgroup PDU_SELFTEST Autotest toru pomiaru IS
 * Układ BTS w trybie DCR.MUX=101 wymusza I_IS ≈ 500 µA na pinie IS.
 * Przy R_SENSE=1.2 kΩ oczekiwane napięcie: 480..720 mV.
 * @{
 */
#define PDU_VERIFY_MIN_MV       430u  ///< Dolna granica akceptacji [mV]
#define PDU_VERIFY_MAX_MV       780u  ///< Górna granica akceptacji [mV]
/** @} */

/** @defgroup PDU_FAULT Obsługa awarii
 * @{
 */
#define PDU_OC_DEBOUNCE_SAMPLES 2u      ///< Ile kolejnych przekroczeń progu = awaria
#define PDU_RETRY_BASE_MS       100u    ///< Początkowy czas back-off [ms] (≥50 ms t_RETRY)
#define PDU_RETRY_MAX_MS        5000u   ///< Maksymalny czas back-off [ms]
#define PDU_RETRY_RESET_MS      10000u  ///< Po tylu ms poprawnej pracy licznik prób zerowany
#define PDU_SPI_FAIL_LIMIT      5u      ///< Tyle kolejnych błędów SPI → ponowna inicjalizacja
#define PDU_WARNING_HOLD_MS     1000u   ///< Czas trzymania flagi hw_warning [ms]

/**
 * @brief Przejmij stan wyjść z układu po resecie STM32.
 *
 * BTS72220 ma niezależne zasilanie VDD — wyjścia mogą pozostać włączone
 * po resecie mikrokontrolera (np. przez watchdog). Wartość 1 przywraca
 * poprzedni stan zamiast gasić kanały.
 */
#define PDU_KEEP_OUTPUTS_AFTER_MCU_RESET 1
/** @} */

/** @defgroup PDU_CH_CFG Konfiguracja domyślna kanałów
 * @c LIMIT_MA = programowy próg prądu [mA]; 0 wyłącza programową ochronę.
 * @c MAX_RETRIES = liczba ponowień przed blokadą; 0 = natychmiastowy latch.
 * @c DEFAULT_ON = stan żądania po starcie.
 * @{
 */
#define PDU_ODRIVE1_LIMIT_MA    6500u  ///< DO USTALENIA — OUT0 IC0, 7 A nom.
#define PDU_ODRIVE1_MAX_RETRIES 5u
#define PDU_ODRIVE1_DEFAULT_ON  false

#define PDU_ODRIVE2_LIMIT_MA    3800u  ///< DO USTALENIA — OUT1 IC0, 4 A nom.
#define PDU_ODRIVE2_MAX_RETRIES 5u
#define PDU_ODRIVE2_DEFAULT_ON  false

#define PDU_ODRIVE3_LIMIT_MA    3800u  ///< DO USTALENIA — OUT2 IC0, 4 A nom.
#define PDU_ODRIVE3_MAX_RETRIES 5u
#define PDU_ODRIVE3_DEFAULT_ON  false

#define PDU_ODRIVE4_LIMIT_MA    6500u  ///< DO USTALENIA — OUT3 IC0, 7 A nom.
#define PDU_ODRIVE4_MAX_RETRIES 5u
#define PDU_ODRIVE4_DEFAULT_ON  false

#define PDU_LIDAR_LIMIT_MA      3000u  ///< DO USTALENIA — OUT0 IC1
#define PDU_LIDAR_MAX_RETRIES   5u
#define PDU_LIDAR_DEFAULT_ON    false

#define PDU_ASSI_LIMIT_MA       2000u  ///< DO USTALENIA — OUT1 IC1
#define PDU_ASSI_MAX_RETRIES    5u
#define PDU_ASSI_DEFAULT_ON     false

/**
 * @brief EBS — brak programowego progu (tylko ochrona sprzętowa).
 * @warning Odcięcie zasilania EBS oznacza zaciągnięcie hamulca.
 *          Politykę bezpieczeństwa należy ustalić zgodnie z regulaminem FS.
 */
#define PDU_EBS_LIMIT_MA        0u
#define PDU_EBS_MAX_RETRIES     10u
#define PDU_EBS_DEFAULT_ON      false

/** @brief RES — brak programowego progu (tylko ochrona sprzętowa). */
#define PDU_RES_LIMIT_MA        0u
#define PDU_RES_MAX_RETRIES     10u
#define PDU_RES_DEFAULT_ON      false
/** @} */

/** @brief Entry function FreeRTOS (generowana przez CubeMX jako „external"). */
extern "C" void PDU_Task_run(void *argument);

/** @brief Inicjalizacja: konfiguracja kanałów i układów BTS72220. */
void PDU_Task_init();

/** @brief Jeden cykl zadania; czas pobierany z FreeRTOS tick counter. */
void PDU_Task_loop();

/**
 * @brief Jeden cykl zadania z jawnym znacznikiem czasu (ułatwia testy jednostkowe).
 * @param now_ms Bieżący czas systemowy [ms].
 */
void PDU_Task_step(uint32_t now_ms);

/**
 * @brief Jednorazowy test komunikacji SPI z oboma układami BTS72220.
 *
 * Wywołać po PDU_Task_init(). Wyniki przechowywane w BtsCommTestResult
 * (dostępne przez bts_comm_test_read() i wysyłane przez CAN_Task jako
 * ramka 0x65 ASMC_CommTest).
 *
 * Testowane kroki dla każdego IC:
 *   1. probe       — READ_STDDIAG ×2, weryfikacja wzorca bitowego
 *   2. init_ok     — zapis DCR/KRC/OCR/RCD bez błędu HAL
 *   3. out_readback — set_outputs(0x0A)→read_outputs()==0x0A
 *                     set_outputs(0x05)→read_outputs()==0x05
 *                     (weryfikuje MOSI i MISO niezależnie od selftest IS)
 *   4. selftest    — IS w trybie DCR.MUX=VERIFY, pomiar ADC, 430–780 mV
 *
 * @note Funkcja zajmuje ~20 ms per IC (delay ADC + SPI transakcje).
 *       Wywoływać tylko w kontekście taska, nie z ISR.
 */
void PDU_run_comm_test();
