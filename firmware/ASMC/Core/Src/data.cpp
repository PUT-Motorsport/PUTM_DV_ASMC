#include "data.hpp"
#include "PDU_Task.hpp" // domyślne stany kanałów (PDU_*_DEFAULT_ON)

extern "C" {
#include "FreeRTOS.h"
#include "task.h"
}

namespace {

PduData g_pdu_data{};
SdcData g_sdc_data{};

PduRequest make_default_request() {
  PduRequest r{};
  r.on[static_cast<uint8_t>(PduCh::ODRIVE1)] = PDU_ODRIVE1_DEFAULT_ON;
  r.on[static_cast<uint8_t>(PduCh::ODRIVE2)] = PDU_ODRIVE2_DEFAULT_ON;
  r.on[static_cast<uint8_t>(PduCh::ODRIVE3)] = PDU_ODRIVE3_DEFAULT_ON;
  r.on[static_cast<uint8_t>(PduCh::ODRIVE4)] = PDU_ODRIVE4_DEFAULT_ON;
  r.on[static_cast<uint8_t>(PduCh::LIDAR)] = PDU_LIDAR_DEFAULT_ON;
  r.on[static_cast<uint8_t>(PduCh::ASSI)] = PDU_ASSI_DEFAULT_ON;
  r.on[static_cast<uint8_t>(PduCh::EBS)] = PDU_EBS_DEFAULT_ON;
  r.on[static_cast<uint8_t>(PduCh::RES)] = PDU_RES_DEFAULT_ON;
  return r;
}

PduRequest g_pdu_request = make_default_request();
PduLimitCfg g_pdu_limit_cfg{};
DvCmd g_dv_cmd{};
BtsCommTestResult g_bts_comm_test{};

} // namespace

// Struktury są małe (kilkadziesiąt bajtów), więc kopiowanie w sekcji
// krytycznej jest krótsze i prostsze niż mutex.

void pdu_data_write(const PduData &src) {
  taskENTER_CRITICAL();
  g_pdu_data = src;
  taskEXIT_CRITICAL();
}

void pdu_data_read(PduData &dst) {
  taskENTER_CRITICAL();
  dst = g_pdu_data;
  taskEXIT_CRITICAL();
}

void pdu_request_set(PduCh ch, bool on) {
  if (ch >= PduCh::COUNT)
    return;
  taskENTER_CRITICAL();
  g_pdu_request.on[static_cast<uint8_t>(ch)] = on;
  taskEXIT_CRITICAL();
}

void pdu_request_reset_latch(PduCh ch) {
  if (ch >= PduCh::COUNT)
    return;
  taskENTER_CRITICAL();
  g_pdu_request.reset_latch[static_cast<uint8_t>(ch)] = true;
  taskEXIT_CRITICAL();
}

void pdu_request_set_from_isr(PduCh ch, bool on) {
  if (ch >= PduCh::COUNT)
    return;
  UBaseType_t saved = taskENTER_CRITICAL_FROM_ISR();
  g_pdu_request.on[static_cast<uint8_t>(ch)] = on;
  taskEXIT_CRITICAL_FROM_ISR(saved);
}

void pdu_request_reset_latch_from_isr(PduCh ch) {
  if (ch >= PduCh::COUNT)
    return;
  UBaseType_t saved = taskENTER_CRITICAL_FROM_ISR();
  g_pdu_request.reset_latch[static_cast<uint8_t>(ch)] = true;
  taskEXIT_CRITICAL_FROM_ISR(saved);
}

void pdu_request_take(PduRequest &dst) {
  taskENTER_CRITICAL();
  dst = g_pdu_request;
  for (bool &flag : g_pdu_request.reset_latch)
    flag = false;
  taskEXIT_CRITICAL();
}

void sdc_data_write(const SdcData &src) {
  taskENTER_CRITICAL();
  g_sdc_data = src;
  taskEXIT_CRITICAL();
}

void sdc_data_read(SdcData &dst) {
  taskENTER_CRITICAL();
  dst = g_sdc_data;
  taskEXIT_CRITICAL();
}

void pdu_limit_cfg_write(const PduLimitCfg &src) {
  taskENTER_CRITICAL();
  g_pdu_limit_cfg = src;
  taskEXIT_CRITICAL();
}

void pdu_limit_cfg_write_from_isr(const PduLimitCfg &src) {
  UBaseType_t saved = taskENTER_CRITICAL_FROM_ISR();
  g_pdu_limit_cfg = src;
  taskEXIT_CRITICAL_FROM_ISR(saved);
}

void pdu_limit_cfg_take(PduLimitCfg &dst) {
  taskENTER_CRITICAL();
  dst = g_pdu_limit_cfg;
  g_pdu_limit_cfg.valid = false;
  taskEXIT_CRITICAL();
}

void dv_cmd_write_from_isr(const DvCmd &src) {
  UBaseType_t saved = taskENTER_CRITICAL_FROM_ISR();
  g_dv_cmd = src;
  taskEXIT_CRITICAL_FROM_ISR(saved);
}

void dv_cmd_read(DvCmd &dst) {
  taskENTER_CRITICAL();
  dst = g_dv_cmd;
  taskEXIT_CRITICAL();
}

void bts_comm_test_write(const BtsCommTestResult &src) {
  taskENTER_CRITICAL();
  g_bts_comm_test = src;
  taskEXIT_CRITICAL();
}

void bts_comm_test_read(BtsCommTestResult &dst) {
  taskENTER_CRITICAL();
  dst = g_bts_comm_test;
  taskEXIT_CRITICAL();
}
