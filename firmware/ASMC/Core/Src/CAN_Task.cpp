#include "CAN_Task.hpp"
#include "data.hpp"

#include "can_driver.hpp"
#include "PUTM_CAN_M.h"

extern "C" {
#include "fdcan.h"
#include "stm32g4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
}

namespace {

putm_ev_can::CanDriver g_can;

uint8_t g_alive = 0;
uint8_t g_reset_cause = 0;

// ---------------------------------------------------------------------------
// Callbacki RX (wykonywane w kontekście przerwania — tylko krótkie operacje)
// ---------------------------------------------------------------------------

void on_ch_cmd(const PUTM_CAN_M_asmc_ch_cmd_t &msg) {
    pdu_request_set_from_isr(PduCh::ODRIVE1, msg.on_odrive1 != 0u);
    pdu_request_set_from_isr(PduCh::ODRIVE2, msg.on_odrive2 != 0u);
    pdu_request_set_from_isr(PduCh::ODRIVE3, msg.on_odrive3 != 0u);
    pdu_request_set_from_isr(PduCh::ODRIVE4, msg.on_odrive4 != 0u);
    pdu_request_set_from_isr(PduCh::LIDAR,   msg.on_lidar   != 0u);
    pdu_request_set_from_isr(PduCh::ASSI,    msg.on_assi    != 0u);
    pdu_request_set_from_isr(PduCh::EBS,     msg.on_ebs     != 0u);
    pdu_request_set_from_isr(PduCh::RES,     msg.on_res     != 0u);

    if (msg.reset_latch_odrive1) pdu_request_reset_latch_from_isr(PduCh::ODRIVE1);
    if (msg.reset_latch_odrive2) pdu_request_reset_latch_from_isr(PduCh::ODRIVE2);
    if (msg.reset_latch_odrive3) pdu_request_reset_latch_from_isr(PduCh::ODRIVE3);
    if (msg.reset_latch_odrive4) pdu_request_reset_latch_from_isr(PduCh::ODRIVE4);
    if (msg.reset_latch_lidar)   pdu_request_reset_latch_from_isr(PduCh::LIDAR);
    if (msg.reset_latch_assi)    pdu_request_reset_latch_from_isr(PduCh::ASSI);
    if (msg.reset_latch_ebs)     pdu_request_reset_latch_from_isr(PduCh::EBS);
    if (msg.reset_latch_res)     pdu_request_reset_latch_from_isr(PduCh::RES);
}

void on_dv_cmd(const PUTM_CAN_M_asmc_dv_cmd_t &msg) {
    DvCmd cmd{};
    cmd.dv_mode    = msg.dv_mode    != 0u;
    cmd.assi_sig1  = msg.assi_sig1  != 0u;
    cmd.buzzer     = msg.buzzer     != 0u;
    cmd.res_bypass = msg.res_bypass != 0u;
    cmd.tick_ms    = static_cast<uint32_t>(xTaskGetTickCount()) * portTICK_PERIOD_MS;
    dv_cmd_write_from_isr(cmd);
}

void on_ch_limit_cfg(const PUTM_CAN_M_asmc_ch_limit_cfg_t &msg) {
    // Skala w DBC: 0.05 A/LSB → konwersja do mA: raw * 50
    PduLimitCfg cfg{};
    cfg.limit_mA[static_cast<uint8_t>(PduCh::ODRIVE1)] = static_cast<uint16_t>(msg.limit_odrive1) * 50u;
    cfg.limit_mA[static_cast<uint8_t>(PduCh::ODRIVE2)] = static_cast<uint16_t>(msg.limit_odrive2) * 50u;
    cfg.limit_mA[static_cast<uint8_t>(PduCh::ODRIVE3)] = static_cast<uint16_t>(msg.limit_odrive3) * 50u;
    cfg.limit_mA[static_cast<uint8_t>(PduCh::ODRIVE4)] = static_cast<uint16_t>(msg.limit_odrive4) * 50u;
    cfg.limit_mA[static_cast<uint8_t>(PduCh::LIDAR)]   = static_cast<uint16_t>(msg.limit_lidar)   * 50u;
    cfg.limit_mA[static_cast<uint8_t>(PduCh::ASSI)]    = static_cast<uint16_t>(msg.limit_assi)    * 50u;
    cfg.limit_mA[static_cast<uint8_t>(PduCh::EBS)]     = static_cast<uint16_t>(msg.limit_ebs)     * 50u;
    cfg.limit_mA[static_cast<uint8_t>(PduCh::RES)]     = static_cast<uint16_t>(msg.limit_res)     * 50u;
    cfg.valid = true;
    pdu_limit_cfg_write_from_isr(cfg);
}

// PDU_Task biegnie co 10 ms, IO_Task co 10 ms — dane starsze niż 3 cykle = nieświeże
constexpr uint32_t PDU_STALE_MS = 30u;
constexpr uint32_t SDC_STALE_MS = 30u;

// ---------------------------------------------------------------------------
// Pomocnicze encodery
// ---------------------------------------------------------------------------

// mA → 0.05 A/LSB; 254 = saturacja (>=12.7 A), 255 = nieprawidłowy (kanał OFF)
uint8_t encode_current(const PduChannelData &ch) {
    if (ch.state != PduChState::ON)
        return 255u;
    uint32_t raw = static_cast<uint32_t>(ch.current_mA) / 50u;
    return raw >= 254u ? 254u : static_cast<uint8_t>(raw);
}

// retries uint8_t → 3 bity CAN (0–7, 7 oznacza "7 lub więcej")
uint8_t encode_retries(uint8_t r) {
    return r > 7u ? 7u : r;
}

// selftest_u_mV → 4 mV/LSB; 255 = niezmierzony (init nie uruchomiony)
uint8_t encode_selftest_u(uint16_t mV, IcInitStage stage) {
    if (stage == IcInitStage::NOT_STARTED)
        return 255u;
    uint32_t raw = mV / 4u;
    return raw >= 255u ? 254u : static_cast<uint8_t>(raw);
}

// board_state: 0=INIT 1=OK 2=DEGRADED 3=FAULT
uint8_t compute_board_state(const PduData &pdu, bool pdu_stale) {
    if (pdu_stale)
        return 3u; // FAULT
    uint8_t running = 0u;
    for (uint8_t i = 0; i < PDU_IC_COUNT; i++) {
        if (pdu.ic[i].init_stage == IcInitStage::NOT_STARTED)
            return 0u; // INIT — IC jeszcze się nie uruchomił
        if (pdu.ic[i].init_stage == IcInitStage::RUNNING)
            running++;
    }
    if (running == PDU_IC_COUNT)
        return 1u; // OK
    return running > 0u ? 2u : 3u; // DEGRADED / FAULT
}

// Odczytuje przyczynę restartu z CSR i kasuje flagi
uint8_t read_reset_cause() {
    uint8_t cause = 0u;
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_OBLRST))  cause = 8u;
    else if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST)) cause = 7u;
    else if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST))  cause = 6u;
    else if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST)) cause = 5u;
    else if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)) cause = 4u;
    else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST))  cause = 3u;
    else if (__HAL_RCC_GET_FLAG(RCC_FLAG_BORRST))  cause = 2u;
    __HAL_RCC_CLEAR_RESET_FLAGS();
    return cause;
}

// ---------------------------------------------------------------------------
// Nadawanie ramek
// ---------------------------------------------------------------------------

void send_sdc(const SdcData &sdc) {
    PUTM_CAN_M_asmc_sdc_t msg{};
    msg.as_sense        = sdc.as_sense ? 1u : 0u;
    msg.res_sense       = sdc.res_sense ? 1u : 0u;
    msg.res_bypass_cmd  = sdc.res_bypass_cmd ? 1u : 0u;
    msg.sdc_closed      = sdc.sdc_closed ? 1u : 0u;
    msg.first_open_point = static_cast<uint8_t>(sdc.first_open_point);
    msg.open_event_cnt  = sdc.open_event_cnt;
    msg.time_since_change = sdc.time_since_change_cs;
    msg.res_go          = sdc.res_go ? 1u : 0u;
    msg.res_estop       = sdc.res_estop ? 1u : 0u;
    msg.res_comm_ok     = sdc.res_comm_ok ? 1u : 0u;
    msg.as_sense_u      = sdc.as_sense_u_dV;
    msg.res_sense_u     = sdc.res_sense_u_dV;
    g_can.Send(PUTM_CAN_M_ASMC_SDC_FRAME_ID, msg);
}

void send_ch_status(const PduData &pdu) {
    PUTM_CAN_M_asmc_ch_status_t msg{};
    const auto &ch = pdu.ch;

    msg.state_odrive1 = static_cast<uint8_t>(ch[0].state);
    msg.state_odrive2 = static_cast<uint8_t>(ch[1].state);
    msg.state_odrive3 = static_cast<uint8_t>(ch[2].state);
    msg.state_odrive4 = static_cast<uint8_t>(ch[3].state);
    msg.state_lidar   = static_cast<uint8_t>(ch[4].state);
    msg.state_assi    = static_cast<uint8_t>(ch[5].state);
    msg.state_ebs     = static_cast<uint8_t>(ch[6].state);
    msg.state_res     = static_cast<uint8_t>(ch[7].state);

    msg.hw_warn_odrive1 = ch[0].hw_warning ? 1u : 0u;
    msg.hw_warn_odrive2 = ch[1].hw_warning ? 1u : 0u;
    msg.hw_warn_odrive3 = ch[2].hw_warning ? 1u : 0u;
    msg.hw_warn_odrive4 = ch[3].hw_warning ? 1u : 0u;
    msg.hw_warn_lidar   = ch[4].hw_warning ? 1u : 0u;
    msg.hw_warn_assi    = ch[5].hw_warning ? 1u : 0u;
    msg.hw_warn_ebs     = ch[6].hw_warning ? 1u : 0u;
    msg.hw_warn_res     = ch[7].hw_warning ? 1u : 0u;

    msg.hw_err_odrive1 = ch[0].hw_error ? 1u : 0u;
    msg.hw_err_odrive2 = ch[1].hw_error ? 1u : 0u;
    msg.hw_err_odrive3 = ch[2].hw_error ? 1u : 0u;
    msg.hw_err_odrive4 = ch[3].hw_error ? 1u : 0u;
    msg.hw_err_lidar   = ch[4].hw_error ? 1u : 0u;
    msg.hw_err_assi    = ch[5].hw_error ? 1u : 0u;
    msg.hw_err_ebs     = ch[6].hw_error ? 1u : 0u;
    msg.hw_err_res     = ch[7].hw_error ? 1u : 0u;

    msg.out_odrive1 = (ch[0].state == PduChState::ON) ? 1u : 0u;
    msg.out_odrive2 = (ch[1].state == PduChState::ON) ? 1u : 0u;
    msg.out_odrive3 = (ch[2].state == PduChState::ON) ? 1u : 0u;
    msg.out_odrive4 = (ch[3].state == PduChState::ON) ? 1u : 0u;
    msg.out_lidar   = (ch[4].state == PduChState::ON) ? 1u : 0u;
    msg.out_assi    = (ch[5].state == PduChState::ON) ? 1u : 0u;
    msg.out_ebs     = (ch[6].state == PduChState::ON) ? 1u : 0u;
    msg.out_res     = (ch[7].state == PduChState::ON) ? 1u : 0u;

    msg.retries_odrive1 = encode_retries(ch[0].retries);
    msg.retries_odrive2 = encode_retries(ch[1].retries);
    msg.retries_odrive3 = encode_retries(ch[2].retries);
    msg.retries_odrive4 = encode_retries(ch[3].retries);
    msg.retries_lidar   = encode_retries(ch[4].retries);
    msg.retries_assi    = encode_retries(ch[5].retries);
    msg.retries_ebs     = encode_retries(ch[6].retries);
    msg.retries_res     = encode_retries(ch[7].retries);

    g_can.Send(PUTM_CAN_M_ASMC_CH_STATUS_FRAME_ID, msg);
}

void send_ch_current(const PduData &pdu) {
    PUTM_CAN_M_asmc_ch_current_t msg{};
    const auto &ch = pdu.ch;
    msg.i_odrive1 = encode_current(ch[0]);
    msg.i_odrive2 = encode_current(ch[1]);
    msg.i_odrive3 = encode_current(ch[2]);
    msg.i_odrive4 = encode_current(ch[3]);
    msg.i_lidar   = encode_current(ch[4]);
    msg.i_assi    = encode_current(ch[5]);
    msg.i_ebs     = encode_current(ch[6]);
    msg.i_res     = encode_current(ch[7]);
    g_can.Send(PUTM_CAN_M_ASMC_CH_CURRENT_FRAME_ID, msg);
}

void send_board_status(const PduData &pdu, const SdcData &sdc, uint32_t now_ms) {
    bool pdu_stale = (now_ms - pdu.tick_ms) > PDU_STALE_MS;
    bool sdc_stale = (now_ms - sdc.tick_ms) > SDC_STALE_MS;

    PUTM_CAN_M_asmc_board_status_t msg{};
    msg.alive_counter  = g_alive++ & 0x0Fu;
    msg.board_state    = compute_board_state(pdu, pdu_stale);
    msg.pdu_data_stale = pdu_stale ? 1u : 0u;
    msg.sdc_data_stale = sdc_stale ? 1u : 0u;

    const IcDiagData &ic0 = pdu.ic[0];
    msg.ic0_init_stage  = static_cast<uint8_t>(ic0.init_stage);
    msg.ic0_vsmon       = ic0.vsmon ? 1u : 0u;
    msg.ic0_sbm         = ic0.sbm ? 1u : 0u;
    msg.ic0_slp         = ic0.slp ? 1u : 0u;
    msg.ic0_lhi         = ic0.lhi ? 1u : 0u;
    msg.ic0_csv         = ic0.csv ? 1u : 0u;
    msg.ic0_ter         = ic0.ter ? 1u : 0u;
    msg.ic0_lhi_cmd     = ic0.lhi_cmd ? 1u : 0u;
    msg.ic0_spi_err_cnt = ic0.spi_err_cnt;
    msg.ic0_selftest_u  = encode_selftest_u(ic0.selftest_u_mV, ic0.init_stage);

    const IcDiagData &ic1 = pdu.ic[1];
    msg.ic1_init_stage  = static_cast<uint8_t>(ic1.init_stage);
    msg.ic1_vsmon       = ic1.vsmon ? 1u : 0u;
    msg.ic1_sbm         = ic1.sbm ? 1u : 0u;
    msg.ic1_slp         = ic1.slp ? 1u : 0u;
    msg.ic1_lhi         = ic1.lhi ? 1u : 0u;
    msg.ic1_csv         = ic1.csv ? 1u : 0u;
    msg.ic1_ter         = ic1.ter ? 1u : 0u;
    msg.ic1_lhi_cmd     = ic1.lhi_cmd ? 1u : 0u;
    msg.ic1_spi_err_cnt = ic1.spi_err_cnt;
    msg.ic1_selftest_u  = encode_selftest_u(ic1.selftest_u_mV, ic1.init_stage);

    g_can.Send(PUTM_CAN_M_ASMC_BOARD_STATUS_FRAME_ID, msg);
}

void send_info() {
    PUTM_CAN_M_asmc_info_t msg{};
    msg.fw_major     = CAN_FW_MAJOR;
    msg.fw_minor     = CAN_FW_MINOR;
    msg.fw_patch     = CAN_FW_PATCH;
    msg.reset_cause  = g_reset_cause;
    msg.git_hash     = CAN_GIT_HASH;
    g_can.Send(PUTM_CAN_M_ASMC_INFO_FRAME_ID, msg);
}

} // namespace

// ===========================================================================
//  API
// ===========================================================================

void CAN_Task_init() {
    g_reset_cause = read_reset_cause();
    g_can.Init(&CAN_FDCAN_HANDLE);

    g_can.RegisterCallback<PUTM_CAN_M_asmc_ch_cmd_t>(
        PUTM_CAN_M_ASMC_CH_CMD_FRAME_ID,
        [](const PUTM_CAN_M_asmc_ch_cmd_t &msg) { on_ch_cmd(msg); });

    g_can.RegisterCallback<PUTM_CAN_M_asmc_ch_limit_cfg_t>(
        PUTM_CAN_M_ASMC_CH_LIMIT_CFG_FRAME_ID,
        [](const PUTM_CAN_M_asmc_ch_limit_cfg_t &msg) { on_ch_limit_cfg(msg); });

    g_can.RegisterCallback<PUTM_CAN_M_asmc_dv_cmd_t>(
        PUTM_CAN_M_ASMC_DV_CMD_FRAME_ID,
        [](const PUTM_CAN_M_asmc_dv_cmd_t &msg) { on_dv_cmd(msg); });

    send_info(); // od razu przy starcie, potem co 1000 ms
}

void CAN_Task_loop() {
    static uint32_t last_current_ms = 0u;
    static uint32_t last_status_ms  = 0u;
    static uint32_t last_info_ms    = 0u;

    uint32_t now_ms = static_cast<uint32_t>(xTaskGetTickCount()) * portTICK_PERIOD_MS;

    SdcData sdc{};
    PduData pdu{};
    sdc_data_read(sdc);
    pdu_data_read(pdu);

    // 10 ms — SDC/RES
    send_sdc(sdc);

    // 50 ms — prądy kanałów
    if ((now_ms - last_current_ms) >= PUTM_CAN_M_ASMC_CH_CURRENT_CYCLE_TIME_MS) {
        send_ch_current(pdu);
        last_current_ms = now_ms;
    }

    // 100 ms — stany kanałów + status płytki
    if ((now_ms - last_status_ms) >= PUTM_CAN_M_ASMC_CH_STATUS_CYCLE_TIME_MS) {
        send_ch_status(pdu);
        send_board_status(pdu, sdc, now_ms);
        last_status_ms = now_ms;
    }

    // 1000 ms — info firmware
    if ((now_ms - last_info_ms) >= PUTM_CAN_M_ASMC_INFO_CYCLE_TIME_MS) {
        send_info();
        last_info_ms = now_ms;
    }
}

extern "C" void CAN_Task_run(void *argument) {
    (void)argument;
    CAN_Task_init();

    TickType_t last = xTaskGetTickCount();
    for (;;) {
        CAN_Task_loop();
        vTaskDelayUntil(&last, pdMS_TO_TICKS(PUTM_CAN_M_ASMC_SDC_CYCLE_TIME_MS));
    }
}
