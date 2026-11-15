#include "BTS72220.hpp"

namespace BTS {

namespace {
constexpr uint32_t SPI_TIMEOUT_MS = 2;
// Opóźnienie wokół zboczy CS. Nota: t_CSN(LEAD), t_CSN(LAG) >= 200 ns,
// t_CSN(TD) >= 500 ns. ~100 iteracji to ok. 1 us przy 170 MHz z zapasem.
constexpr uint32_t CS_DELAY_LOOPS = 100;

// Wzorce odpowiedzi (Tabele 32, 37)
inline bool is_stddiag(uint8_t f) { return (f & 0xC0) == 0x00; }
inline bool is_wrn_or_err(uint8_t f) { return (f & 0xF0) == 0x40; }
inline bool is_out(uint8_t f) { return (f & 0xE0) == 0x80; }
} // namespace

Bts72220::Bts72220(SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port,
                   uint16_t cs_pin)
    : hspi_{hspi}, cs_port_{cs_port}, cs_pin_{cs_pin} {}

void Bts72220::cs_delay() const {
  for (uint32_t i = 0; i < CS_DELAY_LOOPS; i++) {
    __asm__ volatile("nop"); // nie zostanie usunięte przez optymalizator
  }
}

// Jedna ramka 8-bit. rx = odpowiedź na POPRZEDNIĄ ramkę.
Status Bts72220::transfer(uint8_t tx, uint8_t &rx) {
  HAL_GPIO_WritePin(cs_port_, cs_pin_, GPIO_PIN_RESET);
  cs_delay();
  HAL_StatusTypeDef hal =
      HAL_SPI_TransmitReceive(hspi_, &tx, &rx, 1, SPI_TIMEOUT_MS);
  cs_delay();
  HAL_GPIO_WritePin(cs_port_, cs_pin_, GPIO_PIN_SET);
  cs_delay();

  if (hal != HAL_OK) {
    errors_++;
    primed_ = false; // nie wiemy, co układ dostał
    return Status::SPI_ERROR;
  }
  return Status::OK;
}

void Bts72220::on_stddiag(uint8_t frame) {
  stddiag_.raw = frame;
  if (awake_ && stddiag_.slp()) {
    // Układ wrócił do Sleep bez naszej komendy: reset VDD lub LHI
    reset_detected_ = true;
  }
}

// [command] -> [READ_STDDIAG]; response = odpowiedź na command
Status Bts72220::exchange(uint8_t command, uint8_t &response) {
  uint8_t first{};
  Status s = transfer(command, first);
  if (s != Status::OK)
    return s;

  // Pierwsza odpowiedź dotyczy poprzedniego READ_STDDIAG
  if (primed_) {
    if (is_stddiag(first)) {
      on_stddiag(first);
    } else {
      errors_++;
    }
  }

  s = transfer(cmd::READ_STDDIAG, response);
  if (s != Status::OK)
    return s;
  primed_ = true;
  return Status::OK;
}

// Zapis: odpowiedź to na zmianę STDDIAG lub WRNDIAG
Status Bts72220::write(uint8_t command) {
  uint8_t resp{};
  Status s = exchange(command, resp);
  if (s != Status::OK)
    return s;

  if (is_stddiag(resp)) {
    on_stddiag(resp);
    return Status::OK;
  }
  if (is_wrn_or_err(resp)) {
    // WRNDIAG kasuje się po wysłaniu - zachowujemy bity do read_wrndiag()
    wrn_pending_ |= resp & 0x0F;
    return Status::OK;
  }
  errors_++;
  return Status::BAD_RESPONSE;
}

Status Bts72220::set_swr(bool swr) {
  if (swr == swr_)
    return Status::OK;
  Status s = write(cmd::write_dcr(swr, mux_));
  if (s == Status::OK)
    swr_ = swr;
  return s;
}

Status Bts72220::probe() {
  uint8_t resp{};
  Status s = exchange(cmd::READ_STDDIAG, resp);
  if (s != Status::OK)
    return s;
  if (!is_stddiag(resp)) {
    errors_++;
    return Status::BAD_RESPONSE;
  }
  on_stddiag(resp);
  return Status::OK;
}

Status Bts72220::init(const Config &cfg) {
  cfg_ = cfg;

  // Wybudzenie: MUX = 110 (IS wyłączone), SWR = 0
  Status s = write(cmd::write_dcr(false, mux::SENSE_OFF));
  if (s != Status::OK)
    return s;
  mux_ = mux::SENSE_OFF;
  swr_ = false;
  awake_ = true;

  // Bank SWR = 0: KRC, OCR
  if ((s = write(cmd::write_krc(cfg.krc_low_range_mask))) != Status::OK)
    return s;
  if ((s = write(cmd::write_ocr(cfg.ocr_low_threshold_mask))) != Status::OK)
    return s;

  // Bank SWR = 1: RCD
  if ((s = set_swr(true)) != Status::OK)
    return s;
  if ((s = write(cmd::write_rcd(cfg.rcd_latch_mask))) != Status::OK)
    return s;
  if ((s = set_swr(false)) != Status::OK)
    return s;

  reset_detected_ = false;
  return Status::OK;
}

Status Bts72220::sleep() {
  Status s = write(cmd::write_dcr(swr_, mux::SLEEP));
  if (s == Status::OK) {
    mux_ = mux::SLEEP;
    awake_ = false;
  }
  return s;
}

Status Bts72220::set_outputs(uint8_t mask) {
  return write(cmd::write_out(mask));
}

Status Bts72220::read_outputs(uint8_t &mask) {
  uint8_t resp{};
  Status s = exchange(cmd::READ_OUT, resp);
  if (s != Status::OK)
    return s;
  if (!is_out(resp)) {
    if (is_stddiag(resp))
      on_stddiag(resp); // np. V_S < V_S(TP): układ odpowiada tylko STDDIAG
    errors_++;
    return Status::BAD_RESPONSE;
  }
  mask = resp & 0x0F;
  return Status::OK;
}

Status Bts72220::set_sense_channel(uint8_t ch) {
  if (ch >= CHANNEL_COUNT)
    return Status::BAD_ARG;
  Status s = write(cmd::write_dcr(swr_, ch));
  if (s == Status::OK)
    mux_ = ch;
  return s;
}

Status Bts72220::sense_off() {
  Status s = write(cmd::write_dcr(swr_, mux::SENSE_OFF));
  if (s == Status::OK)
    mux_ = mux::SENSE_OFF;
  return s;
}

Status Bts72220::sense_verify() {
  Status s = write(cmd::write_dcr(swr_, mux::VERIFY));
  if (s == Status::OK)
    mux_ = mux::VERIFY;
  return s;
}

Status Bts72220::read_wrndiag(uint8_t &wrn) {
  uint8_t resp{};
  Status s = exchange(cmd::READ_WRNDIAG, resp);
  if (s != Status::OK)
    return s;
  if (!is_wrn_or_err(resp)) {
    if (is_stddiag(resp))
      on_stddiag(resp);
    errors_++;
    return Status::BAD_RESPONSE;
  }
  wrn = (resp & 0x0F) | wrn_pending_;
  wrn_pending_ = 0;
  return Status::OK;
}

Status Bts72220::read_errdiag(uint8_t &err) {
  uint8_t resp{};
  Status s = exchange(cmd::READ_ERRDIAG, resp);
  if (s != Status::OK)
    return s;
  if (!is_wrn_or_err(resp)) {
    if (is_stddiag(resp))
      on_stddiag(resp);
    errors_++;
    return Status::BAD_RESPONSE;
  }
  err = resp & 0x0F;
  return Status::OK;
}

Status Bts72220::clear_latches() {
  Status s = set_swr(false);
  if (s != Status::OK)
    return s;
  return write(cmd::write_hwcr(false, false, true));
}

} // namespace BTS
