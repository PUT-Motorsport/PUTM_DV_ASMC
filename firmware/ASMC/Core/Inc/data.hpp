/**
 * @file data.hpp
 * @brief Współdzielone struktury danych i interfejsy między taskami ASMC.
 *
 * Każda zmienna globalna chroniona jest sekcją krytyczną FreeRTOS.
 * Funkcje z przyrostkiem @c _from_isr są bezpieczne do wywołania
 * z kontekstu przerwania (używają @c taskENTER_CRITICAL_FROM_ISR).
 */

#pragma once
#include <cstdint>

// ============================================================================
//  PDU — kanały zasilania (BTS72220)
// ============================================================================

/**
 * @brief Indeks kanału w tablicach PDU.
 *
 * Kolejność odpowiada fizycznemu rozmieszczeniu:
 * IC0 = OUT0..3 (ODrive), IC1 = OUT0..3 (komponenty DV).
 */
enum class PduCh : uint8_t {
    ODRIVE1, ///< IC0 OUT0 – napęd 1 (7 A)
    ODRIVE2, ///< IC0 OUT1 – napęd 2 (4 A)
    ODRIVE3, ///< IC0 OUT2 – napęd 3 (4 A)
    ODRIVE4, ///< IC0 OUT3 – napęd 4 (7 A)
    LIDAR,   ///< IC1 OUT0 – LIDAR (7 A)
    ASSI,    ///< IC1 OUT1 – ASSI  (4 A)
    EBS,     ///< IC1 OUT2 – EBS   (4 A)
    RES,     ///< IC1 OUT3 – RES   (7 A)
    COUNT,   ///< Liczba kanałów (nie jest prawidłowym indeksem)
};

/// Liczba kanałów PDU.
constexpr uint8_t PDU_CH_COUNT = static_cast<uint8_t>(PduCh::COUNT);
/// Liczba układów BTS72220 na płytce.
constexpr uint8_t PDU_IC_COUNT = 2;

/**
 * @brief Stan maszyny stanów jednego kanału PDU.
 *
 * Wartości liczbowe zgodne z kodowaniem w ramce CAN ASMC_ChStatus.
 */
enum class PduChState : uint8_t {
    OFF     = 0, ///< Wyłączony (brak żądania włączenia)
    ON      = 1, ///< Włączony i w pełni sprawny
    RETRY   = 2, ///< Awaria — oczekiwanie na ponowną próbę (back-off)
    LATCHED = 3, ///< Zablokowany po wyczerpaniu licznika prób; wymaga reset_latch
};

/** @brief Dane diagnostyczne jednego kanału PDU, gotowe do wysłania na CAN. */
struct PduChannelData {
    PduChState state{PduChState::OFF}; ///< Aktualny stan maszyny stanów
    uint16_t current_mA{0};           ///< Zmierzony prąd [mA]
    uint8_t  retries{0};              ///< Licznik ponownych prób od ostatniego resetu
    bool hw_warning{false}; ///< WRNDIAG z BTS72220 (przetężenie/przegrzanie), trzymana 1 s
    bool hw_error{false};   ///< ERRDIAG z BTS72220 (kanał zatrzaśnięty przez IC)
};

/**
 * @brief Etap inicjalizacji układu BTS72220.
 *
 * Publikowany w ramce CAN ASMC_BoardStatus (pola ic*_init_stage).
 */
enum class IcInitStage : uint8_t {
    NOT_STARTED      = 0, ///< init() jeszcze nie wywołany
    NO_SPI_RESPONSE  = 1, ///< Brak odpowiedzi SPI — układ nie odpowiada
    CONFIG_FAILED    = 2, ///< Błąd zapisu rejestrów konfiguracyjnych
    SELFTEST_FAILED  = 3, ///< Napięcie IS w trybie DCR.MUX=101 poza zakresem
    RUNNING          = 4, ///< Układ zainicjowany i sprawny
    COMM_LOST        = 5, ///< Zbyt wiele kolejnych błędów SPI — komunikacja utracona
    REINIT_AFTER_RESET = 6, ///< Ponowna inicjalizacja po wykryciu resetu VDD układu
};

/** @brief Dane diagnostyczne jednego układu BTS72220. */
struct IcDiagData {
    IcInitStage init_stage{IcInitStage::NOT_STARTED}; ///< Etap inicjalizacji
    uint8_t  spi_err_cnt{0};     ///< Licznik błędów SPI (wraps at 255)
    uint16_t selftest_u_mV{0};   ///< Napięcie IS w trybie weryfikacji [mV]
    bool vsmon{false}; ///< STDDIAG: napięcie VS poniżej progu
    bool sbm{false};   ///< STDDIAG: VDS powyżej progu (kanał wybrany przez MUX)
    bool slp{false};   ///< STDDIAG: układ w trybie Sleep
    bool lhi{false};   ///< STDDIAG: wysoki poziom na pinie LHI (widziany przez BTS)
    bool csv{false};   ///< STDDIAG: błąd sumy kontrolnej ramki SPI
    bool ter{false};   ///< STDDIAG: błąd transmisji lub reset VDD
    bool lhi_cmd{false}; ///< Aktualny stan pinu LHI sterowanego przez STM32
};

/** @brief Zestaw danych PDU publikowany przez PDU_Task i odczytywany przez CAN_Task. */
struct PduData {
    PduChannelData ch[PDU_CH_COUNT]{}; ///< Dane wszystkich 8 kanałów
    uint32_t total_current_mA{0};      ///< Suma prądów wszystkich aktywnych kanałów
    IcDiagData ic[PDU_IC_COUNT]{};     ///< Dane diagnostyczne obu układów IC
    uint32_t tick_ms{0};               ///< Znacznik czasu ostatniej aktualizacji [ms]
};

/**
 * @brief Żądania sterowania kanałami PDU.
 *
 * Pole @c on ustawiane przez dowolne zadanie przez @ref pdu_request_set.
 * Pole @c reset_latch jest jednorazowe — kasowane przez @ref pdu_request_take.
 */
struct PduRequest {
    bool on[PDU_CH_COUNT]{};          ///< Żądanie włączenia per kanał
    bool reset_latch[PDU_CH_COUNT]{}; ///< Jednorazowy reset zatrzasku (puls)
};

/**
 * @brief Konfiguracja progów przeciążeniowych (z ramki CAN ASMC_ChLimitCfg).
 *
 * Wartość 0 wyłącza programową ochronę — aktywna jest tylko ochrona sprzętowa BTS.
 * Flaga @c valid ustawiana przez CAN_Task, kasowana przez PDU_Task po zastosowaniu.
 */
struct PduLimitCfg {
    uint16_t limit_mA[PDU_CH_COUNT]{}; ///< Progi prądu per kanał [mA]; 0 = brak progu
    bool valid{false}; ///< true = nowa konfiguracja czeka na zastosowanie
};

/**
 * @brief Zapisuje dane PDU (wołane przez PDU_Task).
 * @param src Dane do zapisania.
 */
void pdu_data_write(const PduData &src);

/**
 * @brief Odczytuje spójną kopię danych PDU (wołane np. przez CAN_Task).
 * @param dst Bufor docelowy.
 */
void pdu_data_read(PduData &dst);

/**
 * @brief Ustawia żądanie włączenia/wyłączenia kanału (task context).
 * @param ch  Numer kanału.
 * @param on  true = żądanie włączenia.
 */
void pdu_request_set(PduCh ch, bool on);

/**
 * @brief Zleca reset zatrzasku LATCHED na kanale (task context).
 * @param ch Numer kanału.
 */
void pdu_request_reset_latch(PduCh ch);

/**
 * @brief Pobiera bieżące żądania i kasuje jednorazowe flagi reset_latch (PDU_Task).
 * @param dst Bufor docelowy.
 */
void pdu_request_take(PduRequest &dst);

/**
 * @brief Ustawia żądanie włączenia/wyłączenia kanału (ISR context).
 * @param ch  Numer kanału.
 * @param on  true = żądanie włączenia.
 */
void pdu_request_set_from_isr(PduCh ch, bool on);

/**
 * @brief Zleca reset zatrzasku LATCHED na kanale (ISR context).
 * @param ch Numer kanału.
 */
void pdu_request_reset_latch_from_isr(PduCh ch);

/**
 * @brief Zapisuje nową konfigurację progów prądu (task context).
 * @param src Nowa konfiguracja.
 */
void pdu_limit_cfg_write(const PduLimitCfg &src);

/**
 * @brief Zapisuje nową konfigurację progów prądu (ISR context).
 * @param src Nowa konfiguracja.
 */
void pdu_limit_cfg_write_from_isr(const PduLimitCfg &src);

/**
 * @brief Pobiera konfigurację i kasuje flagę valid (PDU_Task).
 * @param dst Bufor docelowy.
 */
void pdu_limit_cfg_take(PduLimitCfg &dst);

// ============================================================================
//  SDC / RES
// ============================================================================

/** @brief Punkt topologicznie pierwszego otwarcia łańcucha SDC. */
enum class SdcOpenPoint : uint8_t {
    NONE      = 0, ///< Łańcuch był zamknięty (lub stan nieznany)
    AS_SENSE  = 1, ///< Otwarcie wykryte w punkcie AS_SENSE
    RES_SENSE = 2, ///< Otwarcie wykryte w punkcie RES_SENSE
};

/** @brief Dane SDC i RES publikowane przez IO_Task. */
struct SdcData {
    bool as_sense{false};       ///< Napięcie obecne w punkcie AS_SENSE
    bool res_sense{false};      ///< Napięcie obecne w punkcie RES_SENSE
    bool res_bypass_cmd{false}; ///< Aktualny stan wyjścia przekaźnika RES bypass
    bool sdc_closed{false};     ///< Łańcuch SDC zamknięty (AS_SENSE && RES_SENSE)
    SdcOpenPoint first_open_point{SdcOpenPoint::NONE}; ///< Pierwszy punkt otwarcia (latch)
    uint8_t  open_event_cnt{0};        ///< Licznik zdarzeń otwarcia SDC (wraps at 255)
    uint16_t time_since_change_cs{0};  ///< Czas od ostatniej zmiany stanu [0.01 s]
    bool res_go{false};      ///< RES: sygnał GO (pojazd może ruszać)
    bool res_estop{false};   ///< RES: wciśnięty przycisk e-stop
    bool res_comm_ok{false}; ///< RES: komunikacja z modułem sprawna
    uint8_t as_sense_u_dV{0};  ///< Napięcie w punkcie AS_SENSE [0.1 V]; 255 = brak pomiaru
    uint8_t res_sense_u_dV{0}; ///< Napięcie w punkcie RES_SENSE [0.1 V]; 255 = brak pomiaru
    uint32_t tick_ms{0};       ///< Znacznik czasu ostatniej aktualizacji [ms]
};

/**
 * @brief Zapisuje dane SDC (wołane przez IO_Task).
 * @param src Dane do zapisania.
 */
void sdc_data_write(const SdcData &src);

/**
 * @brief Odczytuje spójną kopię danych SDC (wołane np. przez CAN_Task).
 * @param dst Bufor docelowy.
 */
void sdc_data_read(SdcData &dst);

// ============================================================================
//  DV mode (ASMC_DvCmd)
// ============================================================================

/**
 * @brief Komenda trybu DV z ramki CAN ASMC_DvCmd.
 *
 * Gdy brak świeżej ramki przez czas @ref IO_DV_CMD_TIMEOUT_MS,
 * IO_Task automatycznie przechodzi do stanu bezpiecznego non-DV.
 */
struct DvCmd {
    bool dv_mode{false};    ///< false = tryb manual (kierowca), true = tryb DV
    bool assi_sig1{false};  ///< Stan GPIO ASSI_SIG1 i SIG2 (tylko w trybie DV)
    bool buzzer{false};     ///< Stan GPIO BUZZER (tylko w trybie DV)
    bool res_bypass{false}; ///< Bypass przekaźnika RES (w non-DV zawsze true)
    uint32_t tick_ms{0};    ///< Znacznik czasu odbioru ramki [ms] — do detekcji timeoutu
};

/**
 * @brief Zapisuje komendę DV (ISR context, wywoływane z callbacku CAN).
 * @param src Nowa komenda.
 */
void dv_cmd_write_from_isr(const DvCmd &src);

/**
 * @brief Odczytuje bieżącą komendę DV (wołane przez IO_Task).
 * @param dst Bufor docelowy.
 */
void dv_cmd_read(DvCmd &dst);
