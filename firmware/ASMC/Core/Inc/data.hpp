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
};

struct PduData {
  PduChannelData ch[PDU_CH_COUNT]{};
  uint32_t total_current_mA{0};
  bool ic_ok[PDU_IC_COUNT]{}; // komunikacja SPI i autotest OK
  uint32_t tick_ms{0};        // czas ostatniej aktualizacji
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