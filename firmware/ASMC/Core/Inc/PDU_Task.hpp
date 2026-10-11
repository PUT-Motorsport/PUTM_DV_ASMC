#pragma once
/*
 * PDU_Task - sterowanie dwoma BTS72220-4ESA przez SPI1 (osobne CS).
 *
 *   IC0 (CSN1, IS0 -> ADC1, LHI0): OUT0..3 = ODRIVE1..4
 *   IC1 (CSN2, IS1 -> ADC2, LHI1): OUT0 = LIDAR, OUT1 = ASSI,
 *                                  OUT2 = EBS,   OUT3 = RES
 *
 * Kanały 0 i 3: 5,5 mOhm, nominalnie 7 A, k_ILIS 5500 / 1830
 * Kanały 1 i 2: 13,5 mOhm, nominalnie 4 A, k_ILIS 2500 / 830
 *
 * Wszystkie parametry poniżej. Wartości oznaczone "DO USTALENIA" trzeba
 * zweryfikować z rzeczywistymi obciążeniami przed jazdą.
 */

#include <cstdint>

extern "C" {
#include "main.h"
}

// ============================================================================
//  Sprzęt (nazwy z CubeMX - dopasuj do etykiet pinów w .ioc)
// ============================================================================
#define PDU_SPI_HANDLE          hspi1

#define PDU_IC0_CS_PORT         SPI1_CSN1_GPIO_Port
#define PDU_IC0_CS_PIN          SPI1_CSN1_Pin
#define PDU_IC1_CS_PORT         SPI1_CSN2_GPIO_Port
#define PDU_IC1_CS_PIN          SPI1_CSN2_Pin

#define PDU_IC0_LHI_PORT        LHI0_GPIO_Port
#define PDU_IC0_LHI_PIN         LHI0_Pin
#define PDU_IC1_LHI_PORT        LHI1_GPIO_Port
#define PDU_IC1_LHI_PIN         LHI1_Pin

// ADC z jednym kanałem regularnym (IS0: ADC1_IN1, IS1: ADC2_IN2).
// Źródło ma ok. 9,4 kOhm -> ustaw długi czas próbkowania (np. 247.5 cyklu).
#define PDU_IC0_ADC_HANDLE      hadc1
#define PDU_IC1_ADC_HANDLE      hadc2
#define PDU_ADC_VREF_MV         3300u
#define PDU_ADC_MAX_COUNT       4095u

// ============================================================================
//  Taktowanie
// ============================================================================
#define PDU_TASK_PERIOD_MS      10u   // cykl zadania
#define PDU_DIAG_PERIOD_MS      50u   // odczyt WRNDIAG / ERRDIAG
// Każdy kanał mierzony co 4 * PDU_TASK_PERIOD_MS (multiplekser IS)

// ============================================================================
//  Pomiar prądu
// ============================================================================
#define PDU_RSENSE_OHM          1200u
#define PDU_IS_AUTO_OFFSET      1     // 1 = offset ADC mierzony przy starcie (IS wyłączone)
#define PDU_IS_OFFSET_MAX_MV    200u  // większy offset uznany za błąd -> offset = 0

#define PDU_KILIS_CH03_HIGH     5500u // kanały 0,3, KRC = 0
#define PDU_KILIS_CH03_LOW      1830u // kanały 0,3, KRC = 1
#define PDU_KILIS_CH12_HIGH     2500u // kanały 1,2, KRC = 0
#define PDU_KILIS_CH12_LOW      830u  // kanały 1,2, KRC = 1

// Maski bitowe kanałów (bit n = kanał n)
#define PDU_IC0_KRC_LOW_MASK    0x0u  // niski zakres k_ILIS = lepsza dokładność dla małych prądów
#define PDU_IC1_KRC_LOW_MASK    0x0u
#define PDU_IC0_OCR_LOW_MASK    0x0u  // 1 = niższy sprzętowy próg przeciążenia
#define PDU_IC1_OCR_LOW_MASK    0x0u
#define PDU_IC0_RCD_LATCH_MASK  0x0u  // 1 = brak sprzętowego auto-restartu
#define PDU_IC1_RCD_LATCH_MASK  0x0u

// Autotest toru pomiaru przy starcie (DCR.MUX = 101 -> I_IS = 400..600 uA)
// Oczekiwane napięcie na 1,2 kOhm: 480..720 mV, z zapasem:
#define PDU_VERIFY_MIN_MV       430u
#define PDU_VERIFY_MAX_MV       780u

// ============================================================================
//  Obsługa awarii
// ============================================================================
#define PDU_OC_DEBOUNCE_SAMPLES 2u     // ile kolejnych pomiarów > limit = awaria
#define PDU_RETRY_BASE_MS       100u   // pierwsza przerwa przed ponowieniem (>= 50 ms, t_RETRY)
#define PDU_RETRY_MAX_MS        5000u  // maksymalna przerwa (podwajana co próbę)
#define PDU_RETRY_RESET_MS      10000u // po tylu ms poprawnej pracy licznik prób = 0
#define PDU_SPI_FAIL_LIMIT      5u     // tyle kolejnych błędów SPI -> ic_ok = false i ponowny init
#define PDU_WARNING_HOLD_MS     1000u  // jak długo flaga hw_warning jest widoczna dla CAN

// 1 = po resecie STM32 (np. watchdog) przejmij stan wyjść z układu zamiast
//     je gasić. BTS ma osobne zasilanie VDD, więc kanały mogły zostać włączone.
#define PDU_KEEP_OUTPUTS_AFTER_MCU_RESET 1

// ============================================================================
//  Kanały
//    LIMIT_MA     programowy próg prądu, 0 = wyłączony (zostaje ochrona sprzętowa)
//    MAX_RETRIES  liczba ponowień przed blokadą, 0 = blokada od razu
//    DEFAULT_ON   stan żądania po starcie
// ============================================================================
// IC0 - ODrive                                          DO USTALENIA
#define PDU_ODRIVE1_LIMIT_MA    6500u   // OUT0, 7 A nom.
#define PDU_ODRIVE1_MAX_RETRIES 5u
#define PDU_ODRIVE1_DEFAULT_ON  true

#define PDU_ODRIVE2_LIMIT_MA    3800u   // OUT1, 4 A nom.
#define PDU_ODRIVE2_MAX_RETRIES 5u
#define PDU_ODRIVE2_DEFAULT_ON  true

#define PDU_ODRIVE3_LIMIT_MA    3800u   // OUT2, 4 A nom.
#define PDU_ODRIVE3_MAX_RETRIES 5u
#define PDU_ODRIVE3_DEFAULT_ON  true

#define PDU_ODRIVE4_LIMIT_MA    6500u   // OUT3, 7 A nom.
#define PDU_ODRIVE4_MAX_RETRIES 5u
#define PDU_ODRIVE4_DEFAULT_ON  true

// IC1 - komponenty DV                                   DO USTALENIA
#define PDU_LIDAR_LIMIT_MA      3000u   // OUT0
#define PDU_LIDAR_MAX_RETRIES   5u
#define PDU_LIDAR_DEFAULT_ON    true

#define PDU_ASSI_LIMIT_MA       2000u   // OUT1
#define PDU_ASSI_MAX_RETRIES    5u
#define PDU_ASSI_DEFAULT_ON     true

// EBS i RES są krytyczne dla bezpieczeństwa: odcięcie zasilania EBS zwykle
// oznacza zaciągnięcie hamulca. Domyślnie bez programowego progu (tylko
// ochrona sprzętowa BTS) - ustalić politykę zgodnie z regulaminem FS.
#define PDU_EBS_LIMIT_MA        0u      // OUT2
#define PDU_EBS_MAX_RETRIES     10u
#define PDU_EBS_DEFAULT_ON      true

#define PDU_RES_LIMIT_MA        0u      // OUT3
#define PDU_RES_MAX_RETRIES     10u
#define PDU_RES_DEFAULT_ON      true

// ============================================================================
//  API
// ============================================================================
// Funkcja zadania (Entry Function w CubeMX, Code Generation: As external)
extern "C" void PDU_Task_run(void *argument);

void PDU_Task_init();
void PDU_Task_loop();                // jeden cykl, czas brany z FreeRTOS
void PDU_Task_step(uint32_t now_ms); // jeden cykl z podanym czasem (testy)