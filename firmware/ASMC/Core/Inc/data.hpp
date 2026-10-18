#pragma once
#include <cstdint>

// Kolejność = IC0 kanały 0..3, potem IC1 kanały 0..3 (indeks / 4 = układ)
enum class PduCh : uint8_t {
  ODRIVE1, // IC0 OUT0 (7 A)
  ODRIVE2, // IC0 OUT1 (4 A)
  ODRIVE3, // IC0 OUT2 (4 A)
  ODRIVE4, // IC0 OUT3 (7 A)
  LIDAR,   // IC1 OUT0 (7 A)
  ASSI,    // IC1 OUT1 (4 A)
  EBS,     // IC1 OUT2 (4 A)
  RES,     // IC1 OUT3 (7 A)
  COUNT,
};
constexpr uint8_t PDU_CH_COUNT = static_cast<uint8_t>(PduCh::COUNT);
constexpr uint8_t PDU_IC_COUNT = 2;

// Wartości gotowe do wysłania na CAN
enum class PduChState : uint8_t {
  OFF = 0,     // wyłączony (brak żądania)
  ON = 1,      // włączony
  RETRY = 2,   // awaria, czeka na ponowną próbę
  LATCHED = 3, // zablokowany, wymaga pdu_request_reset_latch()
};

struct PduChannelData {
  PduChState state{PduChState::OFF};
  uint16_t current_mA{0};
  uint8_t retries{0};
  bool hw_warning{false}; // WRNDIAG: przetężenie/przegrzanie od ostatniej publikacji
  bool hw_error{false};   // ERRDIAG: kanał zatrzaśnięty przez IC
};

// Etap inicjalizacji układu BTS72220 (ASMC_BoardStatus.ic*_init_stage)
enum class IcInitStage : uint8_t {
  NOT_STARTED = 0,
  NO_SPI_RESPONSE = 1,
  CONFIG_FAILED = 2,
  SELFTEST_FAILED = 3,
  RUNNING = 4,
  COMM_LOST = 5,
  REINIT_AFTER_RESET = 6,
};

// Dane diagnostyczne jednego układu BTS72220 (ASMC_BoardStatus)
struct IcDiagData {
  IcInitStage init_stage{IcInitStage::NOT_STARTED};
  uint8_t spi_err_cnt{0};
  uint16_t selftest_u_mV{0};
  bool vsmon{false};   // STDDIAG: spadek VS poniżej progu (VS_UNDERVOLTAGE)
  bool sbm{false};     // STDDIAG: Vds powyżej progu (VDS_ABOVE_THRESHOLD)
  bool slp{false};     // STDDIAG: układ w trybie Sleep
  bool lhi{false};     // STDDIAG: wysoki stan pinu LHI (HIGH_LIMP_HOME)
  bool csv{false};     // STDDIAG: błąd sumy kontrolnej
  bool ter{false};     // STDDIAG: błąd transmisji / reset VDD
  bool lhi_cmd{false}; // aktualny stan wyjścia LHI (komenda)
};

struct PduData {
  PduChannelData ch[PDU_CH_COUNT]{};
  uint32_t total_current_mA{0};
  IcDiagData ic[PDU_IC_COUNT]{};
  uint32_t tick_ms{0}; // czas ostatniej aktualizacji
};

struct PduRequest {
  bool on[PDU_CH_COUNT]{};
  bool reset_latch[PDU_CH_COUNT]{};
};

// Wywołuje PDU_Task
void pdu_data_write(const PduData &src);
// Wywołuje np. CAN_Task (dostaje spójną kopię)
void pdu_data_read(PduData &dst);

// Żądania sterowania kanałami (dowolne zadanie)
void pdu_request_set(PduCh ch, bool on);
void pdu_request_reset_latch(PduCh ch);
// Wywołuje PDU_Task: kopiuje żądania i kasuje jednorazowe flagi reset_latch
void pdu_request_take(PduRequest &dst);

// ---------------------------------------------------------------------------
// Dane SDC / RES (ASMC_SDC)
// ---------------------------------------------------------------------------

// Punkt pierwszego otwarcia łańcucha SDC (VT_ASMC_SdcOpenPoint)
enum class SdcOpenPoint : uint8_t {
  NONE = 0,
  AS_SENSE = 1,
  RES_SENSE = 2,
};

struct SdcData {
  bool as_sense{false};       // poziom pinu AS_SENSE
  bool res_sense{false};      // poziom pinu RES_SENSE
  bool res_bypass_cmd{false}; // aktywny bypass RES
  bool sdc_closed{false};     // SDC zamknięty
  SdcOpenPoint first_open_point{SdcOpenPoint::NONE};
  uint8_t open_event_cnt{0};          // licznik zdarzeń otwarcia (zawija się)
  uint16_t time_since_change_cs{0};   // czas od ostatniej zmiany stanu [0.01 s]
  bool res_go{false};                 // RES: sygnał GO
  bool res_estop{false};              // RES: wciśnięty e-stop
  bool res_comm_ok{false};            // RES: komunikacja OK (timeout = false)
  uint8_t as_sense_u_dV{0};          // napięcie AS_SENSE [0.1 V, max 25.4 V]
  uint8_t res_sense_u_dV{0};         // napięcie RES_SENSE [0.1 V, max 25.4 V]
  uint32_t tick_ms{0};
};

// Wywołuje IO_Task
void sdc_data_write(const SdcData &src);
// Wywołuje np. CAN_Task (dostaje spójną kopię)
void sdc_data_read(SdcData &dst);