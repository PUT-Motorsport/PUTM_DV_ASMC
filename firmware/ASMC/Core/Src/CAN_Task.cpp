#include "CAN_Task.hpp"
#include "can_driver.hpp"
#include "PUTM_CAN_M.h"
#include "data.hpp"
#include "fdcan.h"
#include "gpio.h"

extern "C" {
#include "FreeRTOS.h"
#include "task.h"
}

using namespace putm_ev_can;

static CanDriver can;

volatile CanDebug g_can_debug = {};

// ---------------------------------------------------------------------------
// LEDs
//   LED1: IC0 (BTS scalak 0) zainicjowany i sprawny
//   LED2: IC1 (BTS scalak 1) zainicjowany i sprawny
//   LED3: przynajmniej jeden kanał PDU w stanie ON
//   LED4: blink co 100 ms — oznacza że task żyje
// ---------------------------------------------------------------------------
static void update_leds(const PduData &pdu) {
    bool ic0_ok = (pdu.ic[0].init_stage == IcInitStage::RUNNING);
    bool ic1_ok = (pdu.ic[1].init_stage == IcInitStage::RUNNING);

    bool any_on = false;
    for (uint8_t i = 0; i < PDU_CH_COUNT; i++)
        any_on |= (pdu.ch[i].state == PduChState::ON);

    // LEDs are active-LOW (anode → +3V3, cathode → GPIO via R)
    // GPIO_PIN_RESET = LED ON, GPIO_PIN_SET = LED OFF
    HAL_GPIO_WritePin(DEBUG_LED_1_GPIO_Port, DEBUG_LED_1_Pin,
                      ic0_ok ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(DEBUG_LED_2_GPIO_Port, DEBUG_LED_2_Pin,
                      ic1_ok ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(DEBUG_LED_3_GPIO_Port, DEBUG_LED_3_Pin,
                      any_on ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_TogglePin(DEBUG_LED_4_GPIO_Port, DEBUG_LED_4_Pin);
}

// ---------------------------------------------------------------------------
// Callback odbierający ASMC_DvCmd (ISR context)
// ---------------------------------------------------------------------------
static void on_dv_cmd(const PUTM_CAN_M_asmc_dv_cmd_t &msg) {
    DvCmd cmd{};
    cmd.dv_mode    = msg.dv_mode;
    cmd.assi_sig1  = msg.assi_sig1;
    cmd.buzzer     = msg.buzzer;
    cmd.as_relay = msg.as_relay;
    cmd.tick_ms    = static_cast<uint32_t>(xTaskGetTickCountFromISR()) * portTICK_PERIOD_MS;
    dv_cmd_write_from_isr(cmd);
}

// ---------------------------------------------------------------------------
// Callback odbierający ASMC_ChCmd (ISR context)
// ---------------------------------------------------------------------------
static void on_ch_cmd(const PUTM_CAN_M_asmc_ch_cmd_t &msg) {
    pdu_request_set_from_isr(PduCh::ODRIVE1, msg.on_odrive1);
    pdu_request_set_from_isr(PduCh::ODRIVE2, msg.on_odrive2);
    pdu_request_set_from_isr(PduCh::ODRIVE3, msg.on_odrive3);
    pdu_request_set_from_isr(PduCh::ODRIVE4, msg.on_odrive4);
    pdu_request_set_from_isr(PduCh::LIDAR,   msg.on_lidar);
    pdu_request_set_from_isr(PduCh::ASSI,    msg.on_assi);
    pdu_request_set_from_isr(PduCh::EBS,     msg.on_ebs);
    pdu_request_set_from_isr(PduCh::RES,     msg.on_res);

    if (msg.reset_latch_odrive1) pdu_request_reset_latch_from_isr(PduCh::ODRIVE1);
    if (msg.reset_latch_odrive2) pdu_request_reset_latch_from_isr(PduCh::ODRIVE2);
    if (msg.reset_latch_odrive3) pdu_request_reset_latch_from_isr(PduCh::ODRIVE3);
    if (msg.reset_latch_odrive4) pdu_request_reset_latch_from_isr(PduCh::ODRIVE4);
    if (msg.reset_latch_lidar)   pdu_request_reset_latch_from_isr(PduCh::LIDAR);
    if (msg.reset_latch_assi)    pdu_request_reset_latch_from_isr(PduCh::ASSI);
    if (msg.reset_latch_ebs)     pdu_request_reset_latch_from_isr(PduCh::EBS);
    if (msg.reset_latch_res)     pdu_request_reset_latch_from_isr(PduCh::RES);
}

extern "C" void CAN_Task_run(void *argument) {
    (void)argument;
    CAN_Task_init();
    for (;;) {
        CAN_Task_loop();
        osDelay(10);
    }
}

void CAN_Task_init() {
    HAL_FDCAN_ConfigGlobalFilter(
        &hfdcan1,
        FDCAN_ACCEPT_IN_RX_FIFO0,
        FDCAN_ACCEPT_IN_RX_FIFO0,
        FDCAN_FILTER_REMOTE,
        FDCAN_FILTER_REMOTE
    );

    can.Init(&hfdcan1);

    can.RegisterCallback<PUTM_CAN_M_asmc_dv_cmd_t>(
        PUTM_CAN_M_ASMC_DV_CMD_FRAME_ID, on_dv_cmd);
    can.RegisterCallback<PUTM_CAN_M_asmc_ch_cmd_t>(
        PUTM_CAN_M_ASMC_CH_CMD_FRAME_ID, on_ch_cmd);

    // Ustaw LEDy w stan OFF na starcie (active-LOW: GPIO_PIN_SET = wyłączone)
    HAL_GPIO_WritePin(DEBUG_LED_1_GPIO_Port, DEBUG_LED_1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DEBUG_LED_2_GPIO_Port, DEBUG_LED_2_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DEBUG_LED_3_GPIO_Port, DEBUG_LED_3_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DEBUG_LED_4_GPIO_Port, DEBUG_LED_4_Pin, GPIO_PIN_SET);
}

// ---------------------------------------------------------------------------
// Harmonogram TX
//   FDCAN w STM32G4 ma tylko 3 bufory TX FIFO, a ramka 8 B przy 250 kbps
//   zajmuje szynę ~0,5 ms. Wysłanie >3 ramek naraz w jednym cyklu kończy się
//   HAL_ERROR dla 4. i kolejnych (tak ginęły 0x30, 0x64, 0x65).
//   Dlatego ramki okresowe są rozłożone na różne fazy cyklu 10 ms —
//   w jednym cyklu najwyżej 2 ramki (SDC + jedna inna).
// ---------------------------------------------------------------------------
constexpr uint32_t PHASE_CH_CURRENT   = 1;  // % 5   → 50 ms
constexpr uint32_t PHASE_BOARD_STATUS = 2;  // % 10  → 100 ms
constexpr uint32_t PHASE_CH_STATUS    = 4;  // % 10  → 100 ms
constexpr uint32_t PHASE_INFO         = 8;  // % 100 → 1000 ms
constexpr uint32_t PHASE_COMM_TEST    = 18; // % 100 → 1000 ms

static uint32_t s_loop_count = 0;
static uint8_t  s_alive      = 0;

static void check_fdcan_health() {
    FDCAN_ProtocolStatusTypeDef psr;
    HAL_FDCAN_GetProtocolStatus(&hfdcan1, &psr);

    auto diag = can.GetDiagnostics();
    g_can_debug.tx_errors     = diag.tx_errors;
    g_can_debug.tx_count      = diag.tx_count;
    g_can_debug.tec           = hfdcan1.Instance->ECR & 0xFF;
    g_can_debug.rec           = (hfdcan1.Instance->ECR >> 8) & 0x7F;
    g_can_debug.bus_off       = psr.BusOff;
    g_can_debug.error_passive = psr.ErrorPassive;

    if (psr.BusOff) {
        g_can_debug.bus_off_recoveries++;
        HAL_FDCAN_Stop(&hfdcan1);
        osDelay(5);
        HAL_FDCAN_Start(&hfdcan1);
        HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
    }

    if (psr.ErrorPassive) {
        g_can_debug.error_passive_events++;
    }
}

void CAN_Task_loop() {
    s_loop_count++;

    PduData pdu{};
    pdu_data_read(pdu);

    SdcData sdc{};
    sdc_data_read(sdc);

    // co 10 ms (każdy cykl) — ASMC_SDC
    {
        PUTM_CAN_M_asmc_sdc_t sdc_frame{};
        sdc_frame.as_sense          = sdc.as_sense ? 1u : 0u;
        sdc_frame.res_sense         = sdc.res_sense ? 1u : 0u;
        sdc_frame.as_relay_cmd    = sdc.as_relay_cmd ? 1u : 0u;
        sdc_frame.sdc_closed        = sdc.sdc_closed ? 1u : 0u;
        sdc_frame.first_open_point  = static_cast<uint8_t>(sdc.first_open_point);
        sdc_frame.open_event_cnt    = sdc.open_event_cnt;
        sdc_frame.time_since_change = sdc.time_since_change_cs;
        sdc_frame.res_go            = sdc.res_go ? 1u : 0u;
        sdc_frame.res_estop         = sdc.res_estop ? 1u : 0u;
        sdc_frame.res_comm_ok       = sdc.res_comm_ok ? 1u : 0u;
        sdc_frame.as_sense_u        = sdc.as_sense_u_dV;
        sdc_frame.res_sense_u       = sdc.res_sense_u_dV;
        can.Send(PUTM_CAN_M_ASMC_SDC_FRAME_ID, sdc_frame);
    }

    // co 50 ms (5 cykli × 10 ms) — ASMC_ChCurrent
    if (s_loop_count % 5 == PHASE_CH_CURRENT) {
        auto enc = [&](uint8_t i) -> uint8_t {
            if (pdu.ch[i].state != PduChState::ON) return 255u;
            uint32_t raw = pdu.ch[i].current_mA / 50u;
            return raw >= 254u ? 254u : static_cast<uint8_t>(raw);
        };
        PUTM_CAN_M_asmc_ch_current_t curr{};
        curr.i_odrive1 = enc(0);
        curr.i_odrive2 = enc(1);
        curr.i_odrive3 = enc(2);
        curr.i_odrive4 = enc(3);
        curr.i_lidar   = enc(4);
        curr.i_assi    = enc(5);
        curr.i_ebs     = enc(6);
        curr.i_res     = enc(7);
        can.Send(PUTM_CAN_M_ASMC_CH_CURRENT_FRAME_ID, curr);
    }

    // co 100 ms — health check + LEDy (bez TX)
    if (s_loop_count % 10 == 0) {
        check_fdcan_health();
        update_leds(pdu);
    }

    // co 100 ms — ASMC_BoardStatus
    if (s_loop_count % 10 == PHASE_BOARD_STATUS) {
        uint32_t now_ms = static_cast<uint32_t>(xTaskGetTickCount()) * portTICK_PERIOD_MS;

        bool ic0_ok = (pdu.ic[0].init_stage == IcInitStage::RUNNING);
        bool ic1_ok = (pdu.ic[1].init_stage == IcInitStage::RUNNING);
        bool any_comm_lost = (pdu.ic[0].init_stage == IcInitStage::COMM_LOST)
                          || (pdu.ic[1].init_stage == IcInitStage::COMM_LOST);

        // ASMC_BoardStatus — stan scalakow BTS i alive
        PUTM_CAN_M_asmc_board_status_t status{};
        status.alive_counter  = s_alive++ & 0x0F;
        status.board_state    = any_comm_lost ? 3u : (ic0_ok && ic1_ok) ? 1u : 0u;
        status.pdu_data_stale = ((now_ms - pdu.tick_ms) > 30u) ? 1u : 0u;
        status.sdc_data_stale = ((now_ms - sdc.tick_ms)  > 30u) ? 1u : 0u;
        status.ic0_init_stage  = static_cast<uint8_t>(pdu.ic[0].init_stage);
        status.ic1_init_stage  = static_cast<uint8_t>(pdu.ic[1].init_stage);
        status.ic0_spi_err_cnt = pdu.ic[0].spi_err_cnt;
        status.ic1_spi_err_cnt = pdu.ic[1].spi_err_cnt;
        status.ic0_vsmon   = pdu.ic[0].vsmon;
        status.ic0_sbm     = pdu.ic[0].sbm;
        status.ic0_slp     = pdu.ic[0].slp;
        status.ic0_lhi     = pdu.ic[0].lhi;
        status.ic0_csv     = pdu.ic[0].csv;
        status.ic0_ter     = pdu.ic[0].ter;
        status.ic0_lhi_cmd = pdu.ic[0].lhi_cmd;
        status.ic1_vsmon   = pdu.ic[1].vsmon;
        status.ic1_sbm     = pdu.ic[1].sbm;
        status.ic1_slp     = pdu.ic[1].slp;
        status.ic1_lhi     = pdu.ic[1].lhi;
        status.ic1_csv     = pdu.ic[1].csv;
        status.ic1_ter     = pdu.ic[1].ter;
        status.ic1_lhi_cmd = pdu.ic[1].lhi_cmd;
        status.ic0_selftest_u = static_cast<uint8_t>(pdu.ic[0].selftest_u_mV / 4u);
        status.ic1_selftest_u = static_cast<uint8_t>(pdu.ic[1].selftest_u_mV / 4u);
        can.Send(PUTM_CAN_M_ASMC_BOARD_STATUS_FRAME_ID, status);
    }

    // co 100 ms — ASMC_ChStatus
    if (s_loop_count % 10 == PHASE_CH_STATUS) {
        // ASMC_ChStatus — stan kanałów
        // out_* = stan software state machine (ON = 1); hw_out_mask w IcDiagData
        //         zawiera hardware readback z BTS do celów diagnostycznych.
        auto is_on = [&](uint8_t i) -> uint8_t {
            return (pdu.ch[i].state == PduChState::ON) ? 1u : 0u;
        };
        auto sat7 = [](uint8_t r) -> uint8_t { return r > 7u ? 7u : r; };

        PUTM_CAN_M_asmc_ch_status_t ch_status{};
        ch_status.state_odrive1 = static_cast<uint8_t>(pdu.ch[0].state);
        ch_status.state_odrive2 = static_cast<uint8_t>(pdu.ch[1].state);
        ch_status.state_odrive3 = static_cast<uint8_t>(pdu.ch[2].state);
        ch_status.state_odrive4 = static_cast<uint8_t>(pdu.ch[3].state);
        ch_status.state_lidar   = static_cast<uint8_t>(pdu.ch[4].state);
        ch_status.state_assi    = static_cast<uint8_t>(pdu.ch[5].state);
        ch_status.state_ebs     = static_cast<uint8_t>(pdu.ch[6].state);
        ch_status.state_res     = static_cast<uint8_t>(pdu.ch[7].state);
        ch_status.hw_warn_odrive1 = pdu.ch[0].hw_warning;
        ch_status.hw_warn_odrive2 = pdu.ch[1].hw_warning;
        ch_status.hw_warn_odrive3 = pdu.ch[2].hw_warning;
        ch_status.hw_warn_odrive4 = pdu.ch[3].hw_warning;
        ch_status.hw_warn_lidar   = pdu.ch[4].hw_warning;
        ch_status.hw_warn_assi    = pdu.ch[5].hw_warning;
        ch_status.hw_warn_ebs     = pdu.ch[6].hw_warning;
        ch_status.hw_warn_res     = pdu.ch[7].hw_warning;
        ch_status.hw_err_odrive1  = pdu.ch[0].hw_error;
        ch_status.hw_err_odrive2  = pdu.ch[1].hw_error;
        ch_status.hw_err_odrive3  = pdu.ch[2].hw_error;
        ch_status.hw_err_odrive4  = pdu.ch[3].hw_error;
        ch_status.hw_err_lidar    = pdu.ch[4].hw_error;
        ch_status.hw_err_assi     = pdu.ch[5].hw_error;
        ch_status.hw_err_ebs      = pdu.ch[6].hw_error;
        ch_status.hw_err_res      = pdu.ch[7].hw_error;
        ch_status.out_odrive1 = is_on(0);
        ch_status.out_odrive2 = is_on(1);
        ch_status.out_odrive3 = is_on(2);
        ch_status.out_odrive4 = is_on(3);
        ch_status.out_lidar   = is_on(4);
        ch_status.out_assi    = is_on(5);
        ch_status.out_ebs     = is_on(6);
        ch_status.out_res     = is_on(7);
        ch_status.retries_odrive1 = sat7(pdu.ch[0].retries);
        ch_status.retries_odrive2 = sat7(pdu.ch[1].retries);
        ch_status.retries_odrive3 = sat7(pdu.ch[2].retries);
        ch_status.retries_odrive4 = sat7(pdu.ch[3].retries);
        ch_status.retries_lidar   = sat7(pdu.ch[4].retries);
        ch_status.retries_assi    = sat7(pdu.ch[5].retries);
        ch_status.retries_ebs     = sat7(pdu.ch[6].retries);
        ch_status.retries_res     = sat7(pdu.ch[7].retries);
        can.Send(PUTM_CAN_M_ASMC_CH_STATUS_FRAME_ID, ch_status);
    }

    // co 1000 ms — ASMC_Info
    if (s_loop_count % 100 == PHASE_INFO) {
        PUTM_CAN_M_asmc_info_t info{};
        info.fw_major    = 1;
        info.fw_minor    = 0;
        info.fw_patch    = 1;
        info.reset_cause = (RCC->CSR >> 24) & 0xFF;
        can.Send(PUTM_CAN_M_ASMC_INFO_FRAME_ID, info);
    }

    // co 1000 ms — ASMC_CommTest (dopiero po zakończeniu testu BTS)
    if (s_loop_count % 100 == PHASE_COMM_TEST) {
        BtsCommTestResult test{};
        bts_comm_test_read(test);
        if (test.done) {
            PUTM_CAN_M_asmc_comm_test_t ct{};
            ct.ic0_probe_ok        = test.ic[0].probe_ok        ? 1u : 0u;
            ct.ic0_init_ok         = test.ic[0].init_ok         ? 1u : 0u;
            ct.ic0_out_readback_ok = test.ic[0].out_readback_ok ? 1u : 0u;
            ct.ic0_selftest_ok     = test.ic[0].selftest_ok     ? 1u : 0u;
            ct.ic1_probe_ok        = test.ic[1].probe_ok        ? 1u : 0u;
            ct.ic1_init_ok         = test.ic[1].init_ok         ? 1u : 0u;
            ct.ic1_out_readback_ok = test.ic[1].out_readback_ok ? 1u : 0u;
            ct.ic1_selftest_ok     = test.ic[1].selftest_ok     ? 1u : 0u;
            ct.ic0_selftest_mv     = test.ic[0].selftest_mV;
            ct.ic1_selftest_mv     = test.ic[1].selftest_mV;
            can.Send(PUTM_CAN_M_ASMC_COMM_TEST_FRAME_ID, ct);
        }
    }
}
