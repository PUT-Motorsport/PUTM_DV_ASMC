#include "IO_Task.hpp"
#include "data.hpp"

extern "C" {
#include "gpio.h"
#include "FreeRTOS.h"
#include "task.h"
}

namespace {

// Stan wewnętrzny — aktualizowany każdy cykl
struct {
    bool as_sense{false};
    bool res_sense{false};
    bool closed{false};
    bool res_bypass{false};
    SdcOpenPoint first_open{SdcOpenPoint::NONE};
    uint8_t  open_cnt{0};
    uint32_t last_change_ms{0};
} g_sdc;

// Żądanie sterowania przekaźnikiem bypass (atomic read/write, bool = 1 bajt)
volatile bool g_res_bypass_req{false};

inline bool read_as_sense() {
    return HAL_GPIO_ReadPin(AS_SENSE_GPIO_Port, AS_SENSE_Pin) == GPIO_PIN_SET;
}

inline bool read_res_sense() {
    return HAL_GPIO_ReadPin(RES_SENSE_GPIO_Port, RES_SENSE_Pin) == GPIO_PIN_SET;
}

void sdc_update(uint32_t now_ms) {
    bool as  = read_as_sense();
    bool res = read_res_sense();
    bool closed = as && res;

    bool any_change = (as != g_sdc.as_sense || res != g_sdc.res_sense);

    if (any_change) {
        g_sdc.last_change_ms = now_ms;

        if (!closed && g_sdc.closed) {
            // Łańcuch właśnie się otworzył
            if (g_sdc.open_cnt < 255u)
                g_sdc.open_cnt++;
            // Punkt topologicznie wcześniejszy: AS_SENSE → RES_SENSE
            g_sdc.first_open = !as ? SdcOpenPoint::AS_SENSE
                                   : SdcOpenPoint::RES_SENSE;
        } else if (closed && !g_sdc.closed) {
            // Zamknięcie — kasujemy zapamiętany punkt otwarcia
            g_sdc.first_open = SdcOpenPoint::NONE;
        }
    }

    g_sdc.as_sense  = as;
    g_sdc.res_sense = res;
    g_sdc.closed    = closed;
}

void bypass_update() {
    bool req = g_res_bypass_req;
    GPIO_PinState state = req ? GPIO_PIN_SET : GPIO_PIN_RESET;
    HAL_GPIO_WritePin(RES_BYPASS_GPIO_Port, RES_BYPASS_Pin, state);
    g_sdc.res_bypass = req;
}

} // namespace

// ===========================================================================
//  API
// ===========================================================================

void io_set_res_bypass(bool on) {
    g_res_bypass_req = on;
}

void IO_Task_init() {
    // Upewnij się, że bypass jest wyłączony przy starcie
    g_res_bypass_req = false;
    bypass_update();
    g_sdc.last_change_ms = 0u;
}

void IO_Task_loop() {
    uint32_t now_ms = static_cast<uint32_t>(xTaskGetTickCount()) * portTICK_PERIOD_MS;

    bypass_update();
    sdc_update(now_ms);

    // Czas od ostatniej zmiany w centisekundach (0.01 s), nasycony na 65535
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
    // res_go / res_estop / res_comm_ok: z komunikacji z RES (nie zaimplementowane)
    sdc.as_sense_u_dV  = 255u; // brak pomiaru ADC
    sdc.res_sense_u_dV = 255u;
    sdc.tick_ms        = now_ms;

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
