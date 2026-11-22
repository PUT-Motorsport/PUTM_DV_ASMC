#include "PDU_Task.hpp"

#include "BTS72220.hpp"
#include "data.hpp"

#include <array>

extern "C" {
#include "adc.h"
#include "spi.h"
#include "FreeRTOS.h"
#include "task.h"
}

namespace {

constexpr uint8_t CH_PER_IC = BTS::CHANNEL_COUNT;
static_assert(PDU_CH_COUNT == PDU_IC_COUNT * CH_PER_IC,
              "PduCh musi mieć 4 kanały na układ");

struct ChannelCfg {
  uint16_t limit_mA;
  uint8_t max_retries;
  bool default_on;
};

constexpr std::array<ChannelCfg, PDU_CH_COUNT> CHANNEL_CFG{{
    {PDU_ODRIVE1_LIMIT_MA, PDU_ODRIVE1_MAX_RETRIES, PDU_ODRIVE1_DEFAULT_ON},
    {PDU_ODRIVE2_LIMIT_MA, PDU_ODRIVE2_MAX_RETRIES, PDU_ODRIVE2_DEFAULT_ON},
    {PDU_ODRIVE3_LIMIT_MA, PDU_ODRIVE3_MAX_RETRIES, PDU_ODRIVE3_DEFAULT_ON},
    {PDU_ODRIVE4_LIMIT_MA, PDU_ODRIVE4_MAX_RETRIES, PDU_ODRIVE4_DEFAULT_ON},
    {PDU_LIDAR_LIMIT_MA, PDU_LIDAR_MAX_RETRIES, PDU_LIDAR_DEFAULT_ON},
    {PDU_ASSI_LIMIT_MA, PDU_ASSI_MAX_RETRIES, PDU_ASSI_DEFAULT_ON},
    {PDU_EBS_LIMIT_MA, PDU_EBS_MAX_RETRIES, PDU_EBS_DEFAULT_ON},
    {PDU_RES_LIMIT_MA, PDU_RES_MAX_RETRIES, PDU_RES_DEFAULT_ON},
}};

// ---------------------------------------------------------------------------
// Maszyna stanów jednego kanału
//
//   OFF ──żądanie──> ON ──awaria──> RETRY ──po przerwie──> ON
//    ^                │                │
//    └──brak żądania──┘                └──za dużo prób──> LATCHED
//
// ---------------------------------------------------------------------------
class PduChannel {
public:
  void configure(const ChannelCfg &cfg) { cfg_ = cfg; }
  void set_limit_mA(uint16_t mA) { cfg_.limit_mA = mA; }
  void set_request(bool on) { request_ = on; }

  void force_on() { state_ = PduChState::ON; }

  void reset_latch() {
    if (state_ == PduChState::LATCHED) {
      state_ = PduChState::OFF;
      retries_ = 0;
      oc_count_ = 0;
    }
  }

  void report_current(uint16_t mA) {
    if (state_ != PduChState::ON) {
      oc_count_ = 0;
      return;
    }
    current_mA_ = mA;
    if (cfg_.limit_mA == 0 || mA <= cfg_.limit_mA) {
      oc_count_ = 0;
      return;
    }
    if (++oc_count_ >= PDU_OC_DEBOUNCE_SAMPLES)
      pending_fault_ = true;
  }

  void report_hw_fault() {
    if (state_ == PduChState::ON) {
      pending_fault_ = true;
      hw_error_ = true;
    }
  }

  void report_hw_warning(uint32_t now) {
    warning_seen_ = true;
    t_warning_ = now;
  }

  void update(uint32_t now) {
    if (pending_fault_) {
      pending_fault_ = false;
      if (state_ == PduChState::ON)
        enter_fault(now);
    }

    switch (state_) {
    case PduChState::OFF:
      if (request_) {
        if (retries_ > 0 && (now - t_fault_) < backoff_ms())
          state_ = PduChState::RETRY;
        else
          turn_on();
      }
      break;

    case PduChState::ON:
      if (!request_) {
        state_ = PduChState::OFF;
      } else if (retries_ > 0 && (now - t_fault_) >= PDU_RETRY_RESET_MS) {
        retries_ = 0;
      }
      break;

    case PduChState::RETRY:
      if (!request_)
        state_ = PduChState::OFF;
      else if ((now - t_fault_) >= backoff_ms())
        turn_on();
      break;

    case PduChState::LATCHED:
    default:
      break;
    }

    if (state_ != PduChState::ON)
      current_mA_ = 0;
  }

  bool output() const { return state_ == PduChState::ON; }

  bool take_latch_clear() {
    bool f = latch_clear_;
    latch_clear_ = false;
    if (f)
      hw_error_ = false;
    return f;
  }

  PduChannelData snapshot(uint32_t now) const {
    PduChannelData d{};
    d.state = state_;
    d.current_mA = current_mA_;
    d.retries = retries_;
    d.hw_warning = warning_seen_ && (now - t_warning_) < PDU_WARNING_HOLD_MS;
    d.hw_error = hw_error_;
    return d;
  }

private:
  uint32_t backoff_ms() const {
    if (retries_ == 0)
      return 0;
    uint32_t shift = retries_ - 1u;
    if (shift > 15u)
      shift = 15u;
    uint32_t t = static_cast<uint32_t>(PDU_RETRY_BASE_MS) << shift;
    return t > PDU_RETRY_MAX_MS ? PDU_RETRY_MAX_MS : t;
  }

  void turn_on() {
    state_ = PduChState::ON;
    oc_count_ = 0;
    if (retries_ > 0)
      latch_clear_ = true;
  }

  void enter_fault(uint32_t now) {
    if (retries_ < 255)
      retries_++;
    t_fault_ = now;
    oc_count_ = 0;
    state_ = (retries_ > cfg_.max_retries) ? PduChState::LATCHED
                                           : PduChState::RETRY;
  }

  ChannelCfg cfg_{};
  PduChState state_{PduChState::OFF};
  bool request_{false};
  bool pending_fault_{false};
  bool latch_clear_{false};
  bool warning_seen_{false};
  bool hw_error_{false};
  uint8_t retries_{0};
  uint8_t oc_count_{0};
  uint16_t current_mA_{0};
  uint32_t t_fault_{0};
  uint32_t t_warning_{0};
};

// ---------------------------------------------------------------------------
// Kontekst jednego układu
// ---------------------------------------------------------------------------
struct IcCtx {
  BTS::Bts72220 dev;
  ADC_HandleTypeDef *adc;
  GPIO_TypeDef *lhi_port;
  uint16_t lhi_pin;
  GPIO_TypeDef *cs_port;
  uint16_t cs_pin;
  BTS::Config cfg;

  uint16_t offset_mV{0};
  uint16_t selftest_u_mV{0};
  uint8_t sense_ch{0};
  bool sense_valid{false};
  bool initialized{false};
  bool selftest_ok{false};
  bool lhi_cmd{false};
  uint8_t spi_fail{0};
  uint8_t hw_out_mask{0};
  IcInitStage init_stage{IcInitStage::NOT_STARTED};
};

IcCtx g_ic[PDU_IC_COUNT] = {
    {BTS::Bts72220{&PDU_SPI_HANDLE, PDU_IC0_CS_PORT, PDU_IC0_CS_PIN},
     &PDU_IC0_ADC_HANDLE, PDU_IC0_LHI_PORT, PDU_IC0_LHI_PIN, PDU_IC0_CS_PORT,
     PDU_IC0_CS_PIN,
     {PDU_IC0_KRC_LOW_MASK, PDU_IC0_OCR_LOW_MASK, PDU_IC0_RCD_LATCH_MASK}},
    {BTS::Bts72220{&PDU_SPI_HANDLE, PDU_IC1_CS_PORT, PDU_IC1_CS_PIN},
     &PDU_IC1_ADC_HANDLE, PDU_IC1_LHI_PORT, PDU_IC1_LHI_PIN, PDU_IC1_CS_PORT,
     PDU_IC1_CS_PIN,
     {PDU_IC1_KRC_LOW_MASK, PDU_IC1_OCR_LOW_MASK, PDU_IC1_RCD_LATCH_MASK}},
};

std::array<PduChannel, PDU_CH_COUNT> g_ch{};
uint32_t g_last_diag_ms{0};

// ---------------------------------------------------------------------------
// Pomocnicze
// ---------------------------------------------------------------------------
PduChannel &channel(uint8_t ic, uint8_t ch) { return g_ch[ic * CH_PER_IC + ch]; }

uint16_t kilis(uint8_t ch, uint8_t krc_low_mask) {
  bool low = krc_low_mask & (1u << ch);
  bool ch03 = (ch == 0 || ch == 3);
  if (ch03)
    return low ? PDU_KILIS_CH03_LOW : PDU_KILIS_CH03_HIGH;
  return low ? PDU_KILIS_CH12_LOW : PDU_KILIS_CH12_HIGH;
}

bool read_adc_mV(ADC_HandleTypeDef *h, uint16_t &mV) {
  if (HAL_ADC_Start(h) != HAL_OK)
    return false;
  bool ok = HAL_ADC_PollForConversion(h, 2) == HAL_OK;
  uint32_t raw = ok ? HAL_ADC_GetValue(h) : 0;
  HAL_ADC_Stop(h);
  if (!ok)
    return false;
  mV = static_cast<uint16_t>(raw * PDU_ADC_VREF_MV / PDU_ADC_MAX_COUNT);
  return true;
}

uint16_t is_mV_to_mA(uint16_t u_mV, uint16_t offset_mV, uint16_t k) {
  if (u_mV <= offset_mV)
    return 0;
  uint32_t mA = static_cast<uint32_t>(u_mV - offset_mV) * k / PDU_RSENSE_OHM;
  return mA > 0xFFFFu ? 0xFFFFu : static_cast<uint16_t>(mA);
}

void track(IcCtx &ic, BTS::Status s) {
  if (s == BTS::Status::OK) {
    ic.spi_fail = 0;
  } else if (ic.spi_fail < 255) {
    ic.spi_fail++;
  }
}

void short_delay_ms(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms) + 1); }

uint8_t ic_setup(IcCtx &ic) {
  HAL_GPIO_WritePin(ic.cs_port, ic.cs_pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(ic.lhi_port, ic.lhi_pin, GPIO_PIN_RESET);
  ic.lhi_cmd = false;

  uint8_t prev_out = 0;
  uint8_t spi_before = ic.spi_fail;
  track(ic, ic.dev.probe());
  if (ic.dev.read_outputs(prev_out) != BTS::Status::OK)
    prev_out = 0;

  BTS::Status s = ic.dev.init(ic.cfg);
  track(ic, s);
  ic.initialized = (s == BTS::Status::OK);
  if (!ic.initialized) {
    ic.init_stage = (ic.spi_fail > spi_before) ? IcInitStage::NO_SPI_RESPONSE
                                                : IcInitStage::CONFIG_FAILED;
    return prev_out;
  }

  ic.selftest_ok = false;
  ic.selftest_u_mV = 0;
  uint16_t mV = 0;
  if (ic.dev.sense_verify() == BTS::Status::OK) {
    short_delay_ms(2);
    if (read_adc_mV(ic.adc, mV)) {
      ic.selftest_u_mV = mV;
      ic.selftest_ok = (mV >= PDU_VERIFY_MIN_MV && mV <= PDU_VERIFY_MAX_MV);
    }
  }

  ic.init_stage = ic.selftest_ok ? IcInitStage::RUNNING : IcInitStage::SELFTEST_FAILED;

  ic.offset_mV = 0;
  if (ic.dev.sense_off() == BTS::Status::OK) {
    short_delay_ms(2);
#if PDU_IS_AUTO_OFFSET
    if (read_adc_mV(ic.adc, mV) && mV <= PDU_IS_OFFSET_MAX_MV)
      ic.offset_mV = mV;
#endif
  }
  ic.sense_valid = false;
  return prev_out;
}

void publish(uint32_t now) {
  PduData d{};
  for (uint8_t i = 0; i < PDU_CH_COUNT; i++) {
    d.ch[i] = g_ch[i].snapshot(now);
    d.total_current_mA += d.ch[i].current_mA;
  }
  for (uint8_t i = 0; i < PDU_IC_COUNT; i++) {
    IcCtx &ic = g_ic[i];
    IcDiagData &diag = d.ic[i];

    diag.init_stage = (ic.spi_fail >= PDU_SPI_FAIL_LIMIT) ? IcInitStage::COMM_LOST
                                                           : ic.init_stage;
    diag.spi_err_cnt = ic.spi_fail;
    diag.selftest_u_mV = ic.selftest_u_mV;
    diag.lhi_cmd = ic.lhi_cmd;

    BTS::StdDiag std_d = ic.dev.last_stddiag();
    diag.vsmon = std_d.vsmon();
    diag.sbm = std_d.sbm();
    diag.slp = std_d.slp();
    diag.lhi = std_d.lhi();
    diag.csv = std_d.csv();
    diag.ter = std_d.ter();
    diag.hw_out_mask = ic.hw_out_mask;
  }
  d.tick_ms = now;
  pdu_data_write(d);
}

// ---------------------------------------------------------------------------
// Test readback rejestru OUT
// Zapisuje znane wzorce do rejestru OUT i odczytuje je z powrotem.
// Pozwala odróżnić "MOSI sprawny, MISO zepsuty" od "wszystko OK".
// Wyjścia przywracane do 0x00 po teście (PDU_Task_step ustawi je przy
// pierwszym ticku na właściwe wartości).
// ---------------------------------------------------------------------------
static bool run_out_readback(IcCtx &ic) {
    struct { uint8_t write; uint8_t expect; } patterns[] = {
        { 0x0A, 0x0A }, // 1010 — testuje pary bitów (OUT3,OUT1)
        { 0x05, 0x05 }, // 0101 — testuje pary bitów (OUT2,OUT0)
        { 0x0F, 0x0F }, // 1111 — wszystkie ON
        { 0x00, 0x00 }, // 0000 — wszystkie OFF (restore)
    };

    for (auto &p : patterns) {
        if (ic.dev.set_outputs(p.write) != BTS::Status::OK) {
            ic.dev.set_outputs(0x00);
            return false;
        }
        uint8_t mask = 0;
        if (ic.dev.read_outputs(mask) != BTS::Status::OK) {
            ic.dev.set_outputs(0x00);
            return false;
        }
        if (mask != p.expect) {
            ic.dev.set_outputs(0x00);
            return false;
        }
    }
    return true; // 0x00 already written by last pattern
}

} // namespace

// ===========================================================================
//  API
// ===========================================================================
void PDU_Task_init() {
  for (uint8_t i = 0; i < PDU_CH_COUNT; i++) {
    g_ch[i].configure(CHANNEL_CFG[i]);
    g_ch[i].set_request(CHANNEL_CFG[i].default_on);
  }

  for (uint8_t ic = 0; ic < PDU_IC_COUNT; ic++) {
    uint8_t prev_out = ic_setup(g_ic[ic]);
#if PDU_KEEP_OUTPUTS_AFTER_MCU_RESET
    for (uint8_t ch = 0; ch < CH_PER_IC; ch++) {
      if (prev_out & (1u << ch))
        channel(ic, ch).force_on();
    }
#else
    (void)prev_out;
#endif
  }
  g_last_diag_ms = 0;

  PDU_run_comm_test();
}

void PDU_Task_step(uint32_t now) {
  PduRequest req{};
  pdu_request_take(req);

  PduLimitCfg lcfg{};
  pdu_limit_cfg_take(lcfg);
  if (lcfg.valid) {
    for (uint8_t i = 0; i < PDU_CH_COUNT; i++)
      g_ch[i].set_limit_mA(lcfg.limit_mA[i]);
  }

  bool diag_due = (now - g_last_diag_ms) >= PDU_DIAG_PERIOD_MS;
  if (diag_due)
    g_last_diag_ms = now;

  for (uint8_t i = 0; i < PDU_IC_COUNT; i++) {
    IcCtx &ic = g_ic[i];

    if (!ic.initialized || ic.dev.reset_detected() ||
        ic.spi_fail >= PDU_SPI_FAIL_LIMIT) {
      ic_setup(ic);
    }

    if (ic.sense_valid) {
      uint16_t mV = 0;
      if (read_adc_mV(ic.adc, mV)) {
        uint16_t mA = is_mV_to_mA(mV, ic.offset_mV,
                                  kilis(ic.sense_ch, ic.cfg.krc_low_range_mask));
        channel(i, ic.sense_ch).report_current(mA);
      }
    }

    if (diag_due && ic.initialized) {
      uint8_t wrn = 0, err = 0;
      BTS::Status s = ic.dev.read_wrndiag(wrn);
      track(ic, s);
      if (s == BTS::Status::OK) {
        for (uint8_t ch = 0; ch < CH_PER_IC; ch++)
          if (wrn & (1u << ch))
            channel(i, ch).report_hw_warning(now);
      }
      s = ic.dev.read_errdiag(err);
      track(ic, s);
      if (s == BTS::Status::OK) {
        for (uint8_t ch = 0; ch < CH_PER_IC; ch++)
          if (err & (1u << ch))
            channel(i, ch).report_hw_fault();
      }
    }

    bool clear_latch = false;
    uint8_t mask = 0;
    for (uint8_t ch = 0; ch < CH_PER_IC; ch++) {
      uint8_t idx = i * CH_PER_IC + ch;
      PduChannel &c = g_ch[idx];
      c.set_request(req.on[idx]);
      if (req.reset_latch[idx])
        c.reset_latch();
      c.update(now);
      clear_latch |= c.take_latch_clear();
      if (c.output())
        mask |= (1u << ch);
    }

    if (!ic.initialized)
      continue;

    if (clear_latch)
      track(ic, ic.dev.clear_latches());

    track(ic, ic.dev.set_outputs(mask));

    {
      uint8_t rb = 0;
      BTS::Status rbs = ic.dev.read_outputs(rb);
      track(ic, rbs);
      ic.hw_out_mask = (rbs == BTS::Status::OK) ? rb : 0;
    }

    uint8_t next = (ic.sense_ch + 1u) % CH_PER_IC;
    BTS::Status s = ic.dev.set_sense_channel(next);
    track(ic, s);
    ic.sense_ch = next;
    ic.sense_valid = (s == BTS::Status::OK) && (mask & (1u << next));
  }

  publish(now);
}

void PDU_Task_loop() {
  PDU_Task_step(static_cast<uint32_t>(xTaskGetTickCount()) *
                portTICK_PERIOD_MS);
}

extern "C" void PDU_Task_run(void *argument) {
  (void)argument;
  PDU_Task_init();

  TickType_t last = xTaskGetTickCount();
  for (;;) {
    PDU_Task_loop();
    vTaskDelayUntil(&last, pdMS_TO_TICKS(PDU_TASK_PERIOD_MS));
  }
}

// ===========================================================================
//  Test komunikacji SPI z BTS72220 — jednorazowy, wywołany z PDU_Task_init
// ===========================================================================
void PDU_run_comm_test() {
  BtsCommTestResult res{};

  for (uint8_t i = 0; i < PDU_IC_COUNT; i++) {
    IcCtx &ic = g_ic[i];
    BtsCommTestResult::IcResult &r = res.ic[i];

    // ----------------------------------------------------------------
    // Wyniki probe i init pochodzą z ic_setup() — nie powtarzamy init,
    // żeby nie zaburzać stanu IC po starcie.
    // ----------------------------------------------------------------
    r.probe_ok = (ic.init_stage != IcInitStage::NOT_STARTED &&
                  ic.init_stage != IcInitStage::NO_SPI_RESPONSE);

    r.init_ok = ic.initialized;

    // selftest: flaga ustawiana przez ic_setup na podstawie ADC
    r.selftest_ok = ic.selftest_ok;
    r.selftest_mV = ic.selftest_u_mV;

    if (!ic.initialized)
      continue; // nie ma sensu testować dalej jeśli init nie przeszedł

    // ----------------------------------------------------------------
    // Test OUT readback: weryfikuje tor MOSI i MISO niezależnie.
    // Wyniki probe i init weryfikują tylko odpowiedź STDDIAG (format
    // 00xxxxxx), która jest generowana przez IC nawet gdy MISO jest
    // tylko częściowo sprawny. OUT readback wymaga poprawnych danych
    // w obu kierunkach.
    // ----------------------------------------------------------------
    r.out_readback_ok = run_out_readback(ic);

    if (!r.out_readback_ok) {
      // Raportuj w init_stage — widoczne w istniejącej ramce CAN
      // ASMC_BoardStatus bez zmian DBC.
      ic.init_stage = IcInitStage::OUT_READBACK_FAILED;
    }

    // ----------------------------------------------------------------
    // Powtórny selftest IS: ic_setup() już go wykonał, ale powtarzamy
    // żeby uchwycić ewentualne napięcie VS które pojawiło się po chwili
    // (kondensatory ładujące się wolno).
    // ----------------------------------------------------------------
    if (ic.dev.sense_verify() == BTS::Status::OK) {
      short_delay_ms(5); // daj ADC czas na stabilizację (poprzedni: 2 ms)
      uint16_t mV = 0;
      if (read_adc_mV(ic.adc, mV)) {
        r.selftest_mV = mV;
        r.selftest_ok = (mV >= PDU_VERIFY_MIN_MV && mV <= PDU_VERIFY_MAX_MV);
        // Zaktualizuj też IcCtx żeby CAN_Task widział świeżą wartość
        ic.selftest_u_mV = mV;
        ic.selftest_ok   = r.selftest_ok;
        if (r.out_readback_ok) {
          ic.init_stage = r.selftest_ok ? IcInitStage::RUNNING
                                        : IcInitStage::SELFTEST_FAILED;
        }
      }
      ic.dev.sense_off();
    }
  }

  res.done = true;
  bts_comm_test_write(res);
}
