#include "power_mgr.h"
#include "bq25792.h"
#include "ch224a.h"
#include "control.h"
#include "tim.h"
#include "tft_ui.h"
#include <stddef.h>

#define POWER_MGR_SAMPLE_PERIOD_MS 20U
#define POWER_MGR_DETECT_PERIOD_MS 100U
#define POWER_MGR_DISCONNECTED_RETRY_MS 1000U
#define POWER_MGR_MEASUREMENT_MAX_AGE_MS 100U
#define POWER_MGR_FIXED_PDO_TIMEOUT_MS 3000U
#define POWER_MGR_FIXED_PDO_VBUS_TOLERANCE_MV 1000
#define POWER_MGR_SOURCE_CURRENT_MARGIN 0.85f
#define POWER_MGR_SOURCE_OVERCURRENT_MARGIN 0.95f
#define POWER_MGR_COMPLETE_RECHARGE_HYST_V 0.20f
#define POWER_MGR_OVERVOLTAGE_RECOVERY_HYST_V 0.01f
#define POWER_MGR_OVERVOLTAGE_RECOVERY_MS 500U
#define POWER_MGR_HARDWARE_ILIM_A 2.5f

#define POWER_MGR_FIXED_PDO_COUNT 5U

static const uint16_t g_fixed_pdo_voltage_mv[POWER_MGR_FIXED_PDO_COUNT] =
    {5000U, 9000U, 12000U, 15000U, 20000U};

static PowerMgr_Status_t g_status;
static uint32_t g_last_sample_ms;
static uint32_t g_last_detect_ms;
static uint32_t g_last_current_sample_ms;
static uint32_t g_source_connected_since_ms;
static uint32_t g_pdo_request_ms;
static uint32_t g_overvoltage_recovery_since_ms;
static uint8_t g_charge_output_enabled;
static uint8_t g_weld_inhibit;
static uint8_t g_calibration_inhibit;
static uint8_t g_calibration_charge_active;
static uint8_t g_negative_current_tracking;
static uint32_t g_negative_since_ms;
static uint8_t g_overvoltage_latched;
static uint8_t g_overvoltage_recovery_tracking;
static uint8_t g_fixed_pdo_available[POWER_MGR_FIXED_PDO_COUNT];
static uint16_t g_fixed_pdo_current_ma[POWER_MGR_FIXED_PDO_COUNT];
static uint8_t g_selected_pdo_index;
static uint8_t g_pdo_requested;
static uint8_t g_pdo_accepted;
static float g_calibration_target_voltage_v;
static float g_calibration_current_a;

static uint8_t PowerMgr_GetCapacitorVoltage(float *voltage_v)
{
  return (uint8_t)((voltage_v != NULL) &&
                   (Control_GetTotalVoltage(voltage_v) != 0U));
}

static void PowerMgr_SetChargeState(PowerMgr_ChargeState_t state)
{
  g_status.charge_state = state;
}

static void PowerMgr_ApplyChargeOutput(uint8_t enabled)
{
  HAL_GPIO_WritePin(CH_EN_GPIO_Port, CH_EN_Pin,
                    (enabled != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  (void)BQ25792_SetChargeEnabled(enabled);
}

static void PowerMgr_ResetNegotiation(void)
{
  g_pdo_requested = 0U;
  g_pdo_accepted = 0U;
  g_pdo_request_ms = 0U;
  g_status.selected_voltage_mv = 0U;
  g_negative_current_tracking = 0U;
}

static void PowerMgr_SetChargeOutput(uint8_t enabled)
{
  uint8_t next = (enabled != 0U) ? 1U : 0U;

  if (g_weld_inhibit != 0U)
  {
    next = 0U;
  }
  if (g_charge_output_enabled == next)
  {
    if (next == 0U)
    {
      PowerMgr_ResetNegotiation();
    }
    PowerMgr_ApplyChargeOutput(next);
    return;
  }

  if (next == 0U)
  {
    PowerMgr_ResetNegotiation();
  }
  g_charge_output_enabled = next;
  PowerMgr_ApplyChargeOutput(next);
  g_negative_current_tracking = 0U;
  if (next != 0U)
  {
    g_last_current_sample_ms = g_status.measurement_tick_ms;
  }
}

static uint8_t PowerMgr_FixedPdoCode(uint16_t voltage_mv)
{
  switch (voltage_mv)
  {
    case 5000U: return 0U;
    case 9000U: return 1U;
    case 12000U: return 2U;
    case 15000U: return 3U;
    case 20000U: return 4U;
    default: return 0xFFU;
  }
}

static void PowerMgr_ParseFixedPdos(void)
{
  uint8_t data[CH224A_POWER_DATA_SIZE] = {0U};
  uint16_t header;
  uint8_t pdo_count;
  uint8_t i;
  uint8_t j;
  uint32_t best_power_mw = 0U;

  for (i = 0U; i < POWER_MGR_FIXED_PDO_COUNT; i++)
  {
    g_fixed_pdo_available[i] = 0U;
    g_fixed_pdo_current_ma[i] = 0U;
  }
  g_selected_pdo_index = 0xFFU;

  if (CH224A_ReadPowerData(data) != HAL_OK)
  {
    return;
  }
  header = (uint16_t)data[0] | ((uint16_t)data[1] << 8U);
  if ((header == 0U) || ((header & 0x1FU) != 0x01U))
  {
    return;
  }
  pdo_count = (uint8_t)((header >> 12U) & 0x07U);
  if ((pdo_count == 0U) || (2U + (pdo_count * 4U) > CH224A_POWER_DATA_SIZE))
  {
    return;
  }

  for (i = 0U; i < pdo_count; i++)
  {
    uint8_t offset = (uint8_t)(2U + i * 4U);
    uint32_t pdo = (uint32_t)data[offset] |
                   ((uint32_t)data[offset + 1U] << 8U) |
                   ((uint32_t)data[offset + 2U] << 16U) |
                   ((uint32_t)data[offset + 3U] << 24U);
    if (((pdo >> 30U) & 0x03U) != 0U)
    {
      continue;
    }
    {
      uint16_t voltage_mv = (uint16_t)(((pdo >> 10U) & 0x03FFU) * 50U);
      uint16_t current_ma = (uint16_t)((pdo & 0x03FFU) * 10U);
      for (j = 0U; j < POWER_MGR_FIXED_PDO_COUNT; j++)
      {
        if ((g_fixed_pdo_voltage_mv[j] == voltage_mv) && (current_ma != 0U))
        {
          g_fixed_pdo_available[j] = 1U;
          g_fixed_pdo_current_ma[j] = current_ma;
          break;
        }
      }
    }
  }

  for (j = 0U; j < POWER_MGR_FIXED_PDO_COUNT; j++)
  {
    if (g_fixed_pdo_available[j] != 0U)
    {
      uint32_t power_mw =
          ((uint32_t)g_fixed_pdo_voltage_mv[j] *
           (uint32_t)g_fixed_pdo_current_ma[j]) / 1000U;
      if (power_mw >= best_power_mw)
      {
        best_power_mw = power_mw;
        g_selected_pdo_index = j;
      }
    }
  }
}

void PowerMgr_Init(void)
{
  uint32_t now = HAL_GetTick();
  g_status = (PowerMgr_Status_t){0};
  g_status.charge_state = POWER_MGR_CHARGE_WAIT_SOURCE;
  g_last_sample_ms = now;
  g_last_detect_ms = now;
  g_last_current_sample_ms = 0U;
  g_source_connected_since_ms = 0U;
  g_pdo_request_ms = 0U;
  g_overvoltage_recovery_since_ms = 0U;
  g_charge_output_enabled = 0U;
  g_weld_inhibit = 0U;
  g_calibration_inhibit = 0U;
  g_calibration_charge_active = 0U;
  g_negative_current_tracking = 0U;
  g_negative_since_ms = 0U;
  g_overvoltage_latched = 0U;
  g_overvoltage_recovery_tracking = 0U;
  g_selected_pdo_index = 0xFFU;
  g_pdo_requested = 0U;
  g_pdo_accepted = 0U;
  g_calibration_target_voltage_v = 0.0f;
  g_calibration_current_a = 0.0f;

  HAL_GPIO_WritePin(CH_EN_GPIO_Port, CH_EN_Pin, GPIO_PIN_RESET);
  (void)BQ25792_Init();
  CH224A_Init();
  g_status.bq25792_connected = BQ25792_IsConnected();
}

void PowerMgr_Task(void)
{
  uint32_t now = HAL_GetTick();
  if (BQ25792_InterruptPending())
  {
    (void)BQ25792_ProcessInterrupt();
  }
  uint32_t detect_period_ms =
      (g_status.ch224a_connected != 0U) ?
      POWER_MGR_DETECT_PERIOD_MS : POWER_MGR_DISCONNECTED_RETRY_MS;

  if ((uint32_t)(now - g_last_detect_ms) >= detect_period_ms)
  {
    g_last_detect_ms = now;
    (void)CH224A_DetectDevice();
    g_status.ch224a_connected = CH224A_IsConnected();
    if (g_status.ch224a_connected == 0U)
    {
      g_selected_pdo_index = 0xFFU;
      g_source_connected_since_ms = 0U;
    }
    else
    {
      if (g_source_connected_since_ms == 0U)
      {
        g_source_connected_since_ms = now;
      }
      PowerMgr_ParseFixedPdos();
    }
  }

  g_status.source_current_valid =
      ((g_selected_pdo_index != 0xFFU) &&
       (g_fixed_pdo_current_ma[g_selected_pdo_index] != 0U));
  g_status.source_max_current_a =
      g_status.source_current_valid != 0U ?
      (float)g_fixed_pdo_current_ma[g_selected_pdo_index] / 1000.0f : 0.0f;

  if ((uint32_t)(now - g_last_sample_ms) < POWER_MGR_SAMPLE_PERIOD_MS)
  {
    return;
  }
  g_last_sample_ms = now;
  g_status.measurement_valid = 0U;
  g_status.bq25792_connected = BQ25792_IsConnected();
  if (g_status.bq25792_connected != 0U)
  {
    float vbus_v;
    float ibus_a;
    float ibat_a;
    if (BQ25792_ReadMeasurements(&vbus_v, &ibus_a, &ibat_a))
    {
      g_status.input_voltage_v = vbus_v;
      g_status.input_current_a = ibus_a;
      g_status.input_power_w = vbus_v * ibus_a;
      g_status.measurement_valid = 1U;
      g_status.measurement_tick_ms = now;
    }
  }
  g_status.bq25792_connected = BQ25792_IsConnected();

  g_status.status_mask = 0U;
  if (g_status.ch224a_connected != 0U)
  {
    g_status.status_mask |= POWER_MGR_STATUS_CH224A_PRESENT;
  }
  if (g_status.bq25792_connected != 0U)
  {
    g_status.status_mask |= POWER_MGR_STATUS_BQ25792_PRESENT;
  }
  if (g_status.measurement_valid != 0U)
  {
    g_status.status_mask |= POWER_MGR_STATUS_INPUT_VALID;
  }
}

void PowerMgr_ChargeTask(void)
{
  uint32_t now = HAL_GetTick();
  if (BQ25792_HasFault())
  {
    PowerMgr_SetChargeOutput(0U);
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_DISABLED);
    return;
  }
  float capacitor_voltage_v = 0.0f;
  float target_voltage_v;
  float configured_limit_v;
  float target_current_a;
  float overvoltage_cell_v;
  float overvoltage_limit_v;
  uint8_t overvoltage_cell;
  uint8_t capacitor_valid =
      PowerMgr_GetCapacitorVoltage(&capacitor_voltage_v);
  TftUiSettings_t settings = {0};
  uint8_t charge_requested;

  TftUi_GetSettings(&settings);
  target_voltage_v = g_calibration_charge_active != 0U ?
                     g_calibration_target_voltage_v :
                     settings.cell_voltage * (float)settings.capacitor_series;
  configured_limit_v =
      settings.cell_voltage * (float)settings.capacitor_series;
  target_current_a = g_calibration_charge_active != 0U ?
                     g_calibration_current_a : settings.charge_current_a;
  charge_requested = (g_calibration_charge_active != 0U) ||
                     (settings.charge_enable != 0U);

  overvoltage_cell = Control_GetOvervoltageCell(
      &overvoltage_cell, &overvoltage_cell_v, &overvoltage_limit_v);
  if (overvoltage_cell != 0U ||
      (capacitor_valid != 0U && configured_limit_v > 0.0f &&
       capacitor_voltage_v > configured_limit_v))
  {
    g_overvoltage_latched = 1U;
  }

  if (g_overvoltage_latched != 0U)
  {
    uint8_t recovery_safe =
        (capacitor_valid != 0U &&
         configured_limit_v > 0.0f &&
         capacitor_voltage_v <=
             configured_limit_v - POWER_MGR_OVERVOLTAGE_RECOVERY_HYST_V);
    if (recovery_safe != 0U)
    {
      if (g_overvoltage_recovery_tracking == 0U)
      {
        g_overvoltage_recovery_since_ms = now;
        g_overvoltage_recovery_tracking = 1U;
      }
      else if ((uint32_t)(now - g_overvoltage_recovery_since_ms) >=
               POWER_MGR_OVERVOLTAGE_RECOVERY_MS)
      {
        g_overvoltage_latched = 0U;
        g_overvoltage_recovery_tracking = 0U;
      }
    }
    else
    {
      g_overvoltage_recovery_tracking = 0U;
    }

    if (g_overvoltage_latched != 0U)
    {
      PowerMgr_SetChargeOutput(0U);
      PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
      return;
    }
  }

  if (charge_requested == 0U || target_current_a <= 0.0f ||
      g_weld_inhibit != 0U || configured_limit_v <= 0.0f ||
      ((g_calibration_inhibit != 0U) &&
       g_calibration_charge_active == 0U))
  {
    PowerMgr_SetChargeOutput(0U);
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_DISABLED);
    return;
  }

  if (capacitor_valid == 0U)
  {
    PowerMgr_SetChargeOutput(0U);
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
    return;
  }

  if (g_status.charge_state == POWER_MGR_CHARGE_COMPLETE &&
      capacitor_voltage_v >=
          target_voltage_v - POWER_MGR_COMPLETE_RECHARGE_HYST_V)
  {
    return;
  }
  if (capacitor_voltage_v >= target_voltage_v)
  {
    PowerMgr_SetChargeOutput(0U);
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_COMPLETE);
    return;
  }

  if (g_status.ch224a_connected == 0U ||
      g_selected_pdo_index == 0xFFU ||
      g_status.source_current_valid == 0U)
  {
    PowerMgr_SetChargeOutput(0U);
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
    return;
  }

  if (g_pdo_requested == 0U)
  {
    uint8_t code =
        PowerMgr_FixedPdoCode(g_fixed_pdo_voltage_mv[g_selected_pdo_index]);
    if (code == 0xFFU ||
        CH224A_RequestFixedPdo(ch224a_dev.i2c_addr, code) != HAL_OK)
    {
      PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
      return;
    }
    g_pdo_requested = 1U;
    g_pdo_request_ms = HAL_GetTick();
    g_status.selected_voltage_mv =
        g_fixed_pdo_voltage_mv[g_selected_pdo_index];
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_NEGOTIATING);
    return;
  }

  if ((g_status.measurement_valid == 0U) ||
      ((uint32_t)(now - g_status.measurement_tick_ms) >
       POWER_MGR_MEASUREMENT_MAX_AGE_MS))
  {
    PowerMgr_SetChargeOutput(0U);
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
    return;
  }

  {
    int32_t requested_mv =
        (int32_t)g_fixed_pdo_voltage_mv[g_selected_pdo_index];
    int32_t measured_mv = (int32_t)(g_status.input_voltage_v * 1000.0f);
    int32_t error_mv = measured_mv - requested_mv;
    if (error_mv < -POWER_MGR_FIXED_PDO_VBUS_TOLERANCE_MV ||
        error_mv > POWER_MGR_FIXED_PDO_VBUS_TOLERANCE_MV)
    {
      if ((uint32_t)(now - g_pdo_request_ms) >
          POWER_MGR_FIXED_PDO_TIMEOUT_MS)
      {
        PowerMgr_SetChargeOutput(0U);
        PowerMgr_ResetNegotiation();
        PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
      }
      else
      {
        PowerMgr_SetChargeState(POWER_MGR_CHARGE_NEGOTIATING);
      }
      return;
    }
  }

  g_pdo_accepted = 1U;
  if (BQ25792_SetChargeVoltageMv((uint16_t)(target_voltage_v * 1000.0f)) == 0U ||
      BQ25792_SetChargeCurrentMa((uint16_t)(target_current_a * 1000.0f)) == 0U)
  {
    PowerMgr_SetChargeOutput(0U);
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
    return;
  }
  {
    float input_limit_a =
        g_status.source_max_current_a * POWER_MGR_SOURCE_CURRENT_MARGIN;
    if (input_limit_a > POWER_MGR_HARDWARE_ILIM_A)
    {
      input_limit_a = POWER_MGR_HARDWARE_ILIM_A;
    }
    if (BQ25792_SetInputCurrentLimitMa(
            (uint16_t)(input_limit_a * 1000.0f)) == 0U)
    {
      PowerMgr_SetChargeOutput(0U);
      PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
      return;
    }
  }

  if (g_charge_output_enabled == 0U)
  {
    PowerMgr_SetChargeOutput(1U);
  }
  if (g_charge_output_enabled != 0U &&
      g_status.input_current_a >=
          g_status.source_max_current_a * POWER_MGR_SOURCE_OVERCURRENT_MARGIN)
  {
    PowerMgr_SetChargeOutput(0U);
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
    return;
  }
  PowerMgr_SetChargeState(POWER_MGR_CHARGE_CC);
}

uint8_t PowerMgr_IsInputValid(void)
{
  return g_status.measurement_valid;
}

float PowerMgr_GetInputVoltageV(void)
{
  return g_status.input_voltage_v;
}

float PowerMgr_GetInputCurrentA(void)
{
  return g_status.input_current_a;
}

uint8_t PowerMgr_GetStatusMask(void)
{
  return g_status.status_mask;
}

void PowerMgr_GetStatus(PowerMgr_Status_t *status)
{
  if (status != NULL)
  {
    *status = g_status;
  }
}

uint8_t PowerMgr_StartCalibrationCharge(float target_voltage_v, float current_a)
{
  TftUiSettings_t settings = {0};
  TftUi_GetSettings(&settings);
  if (!(target_voltage_v > 0.0f) ||
      !(target_voltage_v <= settings.cell_voltage *
                            (float)settings.capacitor_series) ||
      !(current_a > 0.0f) || !(current_a <= 8.0f) ||
      g_calibration_inhibit == 0U ||
      g_weld_inhibit != 0U ||
      CH224A_IsConnected() == 0U)
  {
    return 0U;
  }
  PowerMgr_SetChargeOutput(0U);
  g_calibration_target_voltage_v = target_voltage_v;
  g_calibration_current_a = current_a;
  g_calibration_charge_active = 1U;
  PowerMgr_ResetNegotiation();
  return 1U;
}

void PowerMgr_StopCalibrationCharge(void)
{
  g_calibration_charge_active = 0U;
  g_calibration_target_voltage_v = 0.0f;
  g_calibration_current_a = 0.0f;
  PowerMgr_SetChargeOutput(0U);
  PowerMgr_ResetNegotiation();
}

void PowerMgr_SetCalibrationMode(uint8_t active)
{
  g_calibration_inhibit = (active != 0U) ? 1U : 0U;
  if (g_calibration_inhibit != 0U)
  {
    PowerMgr_StopCalibrationCharge();
  }
}

void PowerMgr_SetWeldInhibit(uint8_t active)
{
  g_weld_inhibit = (active != 0U) ? 1U : 0U;
  if (g_weld_inhibit != 0U)
  {
    PowerMgr_SetChargeOutput(0U);
  }
}
