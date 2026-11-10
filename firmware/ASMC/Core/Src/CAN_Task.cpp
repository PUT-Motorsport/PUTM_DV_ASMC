#include "CAN_Task.hpp"
#include "can_driver.hpp"
#include "PUTM_CAN_M.h"
#include "fdcan.h"
#include "gpio.h"

using namespace putm_ev_can;

static CanDriver can;

extern "C" void CAN_Task_run(void* argument) {
    CAN_Task_init();
    for(;;) {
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

    can.RegisterCallback<PUTM_CAN_M_dashboard_t>(
        PUTM_CAN_M_DASHBOARD_FRAME_ID,
        [](const PUTM_CAN_M_dashboard_t& msg) {
            HAL_GPIO_WritePin(DEBUG_LED_2_GPIO_Port, DEBUG_LED_2_Pin,
                msg.ready_to_drive_button ? GPIO_PIN_SET : GPIO_PIN_RESET);
            HAL_GPIO_WritePin(DEBUG_LED_3_GPIO_Port, DEBUG_LED_3_Pin,
                msg.ts_activation_button ? GPIO_PIN_SET : GPIO_PIN_RESET);
            HAL_GPIO_WritePin(DEBUG_LED_4_GPIO_Port, DEBUG_LED_4_Pin,
                msg.user_button ? GPIO_PIN_SET : GPIO_PIN_RESET);
        }
    );
}

static uint32_t s_loop_count   = 0;
static uint8_t  s_alive        = 0;

void CAN_Task_loop() {
    s_loop_count++;

    // TX asmc_board_status co 100ms (10 ticków × 10ms)
    if (s_loop_count % 10 == 0) {
        PUTM_CAN_M_asmc_board_status_t status{};
        status.alive_counter = s_alive++ & 0x0F;
        status.board_state   = 0;
        can.Send(PUTM_CAN_M_ASMC_BOARD_STATUS_FRAME_ID, status);
    }

    // TX asmc_info co 1000ms (100 ticków × 10ms)
    if (s_loop_count % 100 == 0) {
        PUTM_CAN_M_asmc_info_t info{};
        info.fw_major    = 1;
        info.fw_minor    = 0;
        info.fw_patch    = 0;
        info.reset_cause = (RCC->CSR >> 24) & 0xFF;
        can.Send(PUTM_CAN_M_ASMC_INFO_FRAME_ID, info);
    }
}
