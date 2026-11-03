#include "IO_Task.hpp"
#include "data.hpp"

extern "C" {
#include "gpio.h"
#include "FreeRTOS.h"
#include "task.h"
}

namespace {

// -----------------------------------------------------------------------
// Stan SDC
// -----------------------------------------------------------------------
struct {
    bool as_sense{false};
    bool res_sense{false};
    bool closed{false};
    bool res_bypass{false};
    SdcOpenPoint first_open{SdcOpenPoint::NONE};
    uint8_t  open_cnt{0};
    uint32_t last_change_ms{0};
} g_sdc;

inline bool read_as_sense() {
    return HAL_GPIO_ReadPin(AS_SENSE_GPIO_Port, AS_SENSE_Pin) == GPIO_PIN_SET;
}

inline bool read_res_sense() {
    return HAL_GPIO_ReadPin(RES_SENSE_GPIO_Port, RES_SENSE_Pin) == GPIO_PIN_SET;
}

// -----------------------------------------------------------------------
// Sterowanie wyjściami GPIO
// -----------------------------------------------------------------------
void set_res_bypass(bool on) {
    HAL_GPIO_WritePin(RES_BYPASS_GPIO_Port, RES_BYPASS_Pin,
                      on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    g_sdc.res_bypass = on;
}

void set_assi(bool sig1) {
    GPIO_PinState state = sig1 ? GPIO_PIN_SET : GPIO_PIN_RESET;
    HAL_GPIO_WritePin(ASSI_SIG1_GPIO_Port, ASSI_SIG1_Pin, state);
    HAL_GPIO_WritePin(ASSI_SIG2_GPIO_Port, ASSI_SIG2_Pin, state); // zapasowy, lustrzany
}

void set_buzzer(bool on) {
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin,
                      on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

// Lista kanałów PDU zależnych od trybu DV (wyłączane w trybie manual)
constexpr PduCh DV_CHANNELS[] = {
    PduCh::ODRIVE1, PduCh::ODRIVE2, PduCh::ODRIVE3, PduCh::ODRIVE4,
    PduCh::LIDAR, PduCh::ASSI, PduCh::EBS, PduCh::RES,
};

void force_dv_channels(bool on) {
    for (PduCh ch : DV_CHANNELS)
        pdu_request_set(ch, on);
}

// -----------------------------------------------------------------------
// SDC update
// -----------------------------------------------------------------------
void sdc_update(uint32_t now_ms) {
    bool as  = read_as_sense();
    bool res = read_res_sense();
    bool closed = as && res;

    bool any_change = (as != g_sdc.as_sense || res != g_sdc.res_sense);

    if (any_change) {
        g_sdc.last_change_ms = now_ms;

        if (!closed && g_sdc.closed) {
            if (g_sdc.open_cnt < 255u)
                g_sdc.open_cnt++;
            g_sdc.first_open = !as ? SdcOpenPoint::AS_SENSE
                                   : SdcOpenPoint::RES_SENSE;
        } else if (closed && !g_sdc.closed) {
            g_sdc.first_open = SdcOpenPoint::NONE;
        }
    }

    g_sdc.as_sense  = as;
    g_sdc.res_sense = res;
    g_sdc.closed    = closed;
}

} // namespace

// ===========================================================================
//  API
// ===========================================================================

void IO_Task_init() {
    set_res_bypass(true);  // bezpieczny stan startowy: bypass ON (non-DV)
    set_assi(false);
    set_buzzer(false);
    force_dv_channels(false);
    g_sdc.last_change_ms = 0u;
}

void IO_Task_loop() {
    uint32_t now_ms = static_cast<uint32_t>(xTaskGetTickCount()) * portTICK_PERIOD_MS;

    // -------------------------------------------------------------------
    // Tryb DV — pobierz komendę i sprawdź timeout
    // -------------------------------------------------------------------
    DvCmd cmd{};
    dv_cmd_read(cmd);

    bool dv_active = cmd.dv_mode &&
                     ((now_ms - cmd.tick_ms) < IO_DV_CMD_TIMEOUT_MS);

    if (dv_active) {
        // DV mode: kanały kontrolowane przez ASMC_ChCmd, sygnały przez DvCmd
        set_res_bypass(cmd.res_bypass);
        set_assi(cmd.assi_sig1);
        set_buzzer(cmd.buzzer);
    } else {
        // Non-DV (manual lub timeout): wymuś wyłączenie kanałów DV
        force_dv_channels(false);
        set_res_bypass(true);  // bypass ON gdy nie ma RES w torze SDC
        set_assi(false);
        set_buzzer(false);
    }

    // -------------------------------------------------------------------
    // SDC / RES odczyty
    // -------------------------------------------------------------------
    sdc_update(now_ms);

    uint32_t elapsed_ms = now_ms - g_sdc.last_change_ms;
    uint32_t elapsed_cs = elapsed_ms / 10u;
    if (elapsed_cs > 65535u)
        elapsed_cs = 65535u;

    SdcData sdc{};
    sdc.as_sense             = g_sdc.as_sense;
    sdc.res_sense            = g_sdc.res_sense;
    sdc.res_bypass_cmd       = g_sdc.res_bypass;
    sdc.sdc_closed           = g_sdc.closed;
    sdc.first_open_point     = g_sdc.first_open;
    sdc.open_event_cnt       = g_sdc.open_cnt;
    sdc.time_since_change_cs = static_cast<uint16_t>(elapsed_cs);
    sdc.as_sense_u_dV        = 255u;
    sdc.res_sense_u_dV       = 255u;
    sdc.tick_ms              = now_ms;

    sdc_data_write(sdc);
}

extern "C" void IO_Task_run(void *argument) {
    (void)argument;
    IO_Task_init();

    TickType_t last = xTaskGetTickCount();
    for (;;) {
        IO_Task_loop();
        vTaskDelayUntil(&last, pdMS_TO_TICKS(IO_TASK_PERIOD_MS));
    }
}
