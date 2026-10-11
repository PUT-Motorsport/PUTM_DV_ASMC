#pragma once
/*
 * Sterownik niskopoziomowy Infineon BTS72220-4ESA (SPOC +2).
 *
 * Jedna instancja = jeden układ z własnym pinem CS (bez daisy chain).
 * Brak logiki aplikacji: tylko rejestry, ramki SPI i diagnostyka.
 *
 * Konfiguracja SPI (nota, rozdz. 10):
 *   - tryb 1: CPOL = 0, CPHA = 1 (SI próbkowane na zboczu opadającym SCLK)
 *   - 8 bit, MSB first, f_SCLK <= 5 MHz
 *   - CS sterowany programowo (GPIO), w spoczynku w stanie wysokim
 *
 * Protokół: odpowiedź na komendę przychodzi w NASTĘPNEJ ramce (rozdz. 10.5).
 * Każda operacja = [komenda] + [odczyt STDDIAG]. Druga odpowiedź to wynik
 * komendy, a odpowiedź na odczyt STDDIAG odbierana jest na początku kolejnej
 * operacji, dzięki czemu stan układu (TER, SLP, VSMON, LHI) śledzimy za darmo.
 */

#include <cstdint>

extern "C" {
#include "main.h" // SPI_HandleTypeDef, GPIO_TypeDef, HAL_*
}

namespace BTS {

constexpr uint8_t CHANNEL_COUNT = 4;

// ---------------------------------------------------------------------------
// Ramki SPI (Tabele 32, 34-37, 41 noty)
// ---------------------------------------------------------------------------
namespace cmd {
// Odczyt rejestrów diagnostycznych
constexpr uint8_t READ_WRNDIAG = 0x01;
constexpr uint8_t READ_STDDIAG = 0x02;
constexpr uint8_t READ_ERRDIAG = 0x03;
// Odczyt rejestrów konfiguracyjnych (0xxx aaaa)
constexpr uint8_t READ_OUT = 0x00;
constexpr uint8_t READ_OCR = 0x04;
constexpr uint8_t READ_KRC = 0x05;
constexpr uint8_t READ_HWCR = 0x06;
constexpr uint8_t READ_DCR = 0x07;
constexpr uint8_t READ_RCS = 0x08;
constexpr uint8_t READ_SRC = 0x09;
constexpr uint8_t READ_RCD = 0x0C;
constexpr uint8_t READ_PCS = 0x0D;
constexpr uint8_t READ_ICS = 0x0E;

// Zapis: OUT (100x dddd), niezależny od DCR.SWR
constexpr uint8_t write_out(uint8_t mask) { return 0x80 | (mask & 0x0F); }
// Zapis przy DCR.SWR = 0
constexpr uint8_t write_ocr(uint8_t mask) { return 0xC0 | (mask & 0x0F); }
constexpr uint8_t write_krc(uint8_t mask) { return 0xD0 | (mask & 0x0F); }
constexpr uint8_t write_hwcr(bool col, bool rst, bool clc) {
  return 0xE0 | (col ? 0x04 : 0) | (rst ? 0x02 : 0) | (clc ? 0x01 : 0);
}
// Zapis przy DCR.SWR = 1
constexpr uint8_t write_rcd(uint8_t mask) { return 0xC0 | (mask & 0x0F); }
// Zapis DCR (zawsze dostępny): 1111 SWR MUX[2:0]
constexpr uint8_t write_dcr(bool swr, uint8_t mux) {
  return 0xF0 | (swr ? 0x08 : 0) | (mux & 0x07);
}
} // namespace cmd

// Wartości DCR.MUX
namespace mux {
constexpr uint8_t VERIFY = 0b101;    // tryb weryfikacji pomiaru (I_IS ~ 500 uA)
constexpr uint8_t SENSE_OFF = 0b110; // IS w stanie wysokiej impedancji
constexpr uint8_t SLEEP = 0b111;     // tryb uśpienia
} // namespace mux

// ---------------------------------------------------------------------------
// STDDIAG (00 TER CSV LHI SLP SBM VSMON)
// ---------------------------------------------------------------------------
struct StdDiag {
  uint8_t raw{0x24}; // wartość domyślna po włączeniu zasilania
  bool ter() const { return raw & 0x20; }   // błąd transmisji / po resecie VDD
  bool csv() const { return raw & 0x10; }   // błąd sumy kontrolnej
  bool lhi() const { return raw & 0x08; }   // stan wysoki na LHI
  bool slp() const { return raw & 0x04; }   // układ w trybie Sleep
  bool sbm() const { return raw & 0x02; }   // switch bypass monitor
  bool vsmon() const { return raw & 0x01; } // spadek VS poniżej V_S(UV)
};

enum class Status : uint8_t {
  OK,
  SPI_ERROR,    // błąd HAL (timeout, zajęte SPI)
  BAD_RESPONSE, // odpowiedź niezgodna z oczekiwanym wzorcem
  BAD_ARG,
};

struct Config {
  uint8_t krc_low_range_mask{0};     // KRC.KRCn: 1 = niski zakres k_ILIS
  uint8_t ocr_low_threshold_mask{0}; // OCR.OCTn: 1 = niższy próg przeciążenia
  uint8_t rcd_latch_mask{0};         // RCD.RCDn: 1 = bez auto-restartu (latch)
};

class Bts72220 {
public:
  Bts72220(SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port, uint16_t cs_pin);

  // Odczyt STDDIAG, sprawdza czy układ odpowiada poprawną ramką
  Status probe();
  // Wybudzenie (MUX = 110) i zapis konfiguracji. NIE zmienia rejestru OUT.
  Status init(const Config &cfg);
  // Usypia układ (MUX = 111) - wszystkie wyjścia sterowane przez SPI gasną
  Status sleep();

  // Sterowanie wyjściami
  Status set_outputs(uint8_t mask);
  Status read_outputs(uint8_t &mask);

  // Multiplekser pomiaru prądu
  Status set_sense_channel(uint8_t ch); // 0..3
  Status sense_off();
  Status sense_verify();
  uint8_t sense_mux() const { return mux_; }

  // Diagnostyka
  // WRNn: przetężenie / przegrzanie wykryte od ostatniego odczytu
  // (uwzględnia też WRNDIAG odebrane jako odpowiedź na zapisy)
  Status read_wrndiag(uint8_t &wrn);
  // ERRn: kanał zatrzaśnięty sprzętowo po wyczerpaniu auto-restartów
  Status read_errdiag(uint8_t &err);
  // Kasuje liczniki restartów i zatrzaski wszystkich kanałów (HWCR.CLC)
  Status clear_latches();

  StdDiag last_stddiag() const { return stddiag_; }
  // true, jeśli układ zgłosił Sleep, choć powinien być wybudzony
  // (np. zanik VDD) - wymagane ponowne init(). Flaga kasowana przez init().
  bool reset_detected() const { return reset_detected_; }
  uint32_t error_count() const { return errors_; }

private:
  Status transfer(uint8_t tx, uint8_t &rx);
  Status exchange(uint8_t command, uint8_t &response);
  Status write(uint8_t command);
  Status set_swr(bool swr);
  void on_stddiag(uint8_t frame);
  void cs_delay() const;

  SPI_HandleTypeDef *hspi_;
  GPIO_TypeDef *cs_port_;
  uint16_t cs_pin_;

  Config cfg_{};
  StdDiag stddiag_{};
  uint8_t mux_{mux::SLEEP};
  bool swr_{false};
  bool primed_{false}; // poprzednia ramka była odczytem STDDIAG
  bool awake_{false};
  bool reset_detected_{false};
  uint8_t wrn_pending_{0};
  uint32_t errors_{0};
};

} // namespace BTS