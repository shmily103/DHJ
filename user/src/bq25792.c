#include "bq25792.h"
#include "i2c.h"

#define BQ25792_I2C_ADDRESS_7BIT 0x6BU

#define BQ25792_REG_MIN_SYS_VOLTAGE 0x00U
#define BQ25792_REG_CHARGE_VOLTAGE  0x01U
#define BQ25792_REG_CHARGE_CURRENT  0x03U
#define BQ25792_REG_INPUT_VOLTAGE   0x05U
#define BQ25792_REG_INPUT_CURRENT   0x06U
#define BQ25792_REG_RECHARGE_CONTROL 0x0AU
#define BQ25792_REG_CHARGER_CONTROL_0 0x0FU
#define BQ25792_REG_CHARGER_CONTROL_1 0x10U
#define BQ25792_REG_CHARGER_CONTROL_3 0x12U
#define BQ25792_REG_ADC_CONTROL 0x2EU
#define BQ25792_REG_ADC_DISABLE_0 0x2FU
#define BQ25792_REG_IBUS_ADC 0x31U
#define BQ25792_REG_IBAT_ADC 0x33U
#define BQ25792_REG_VBUS_ADC 0x35U
#define BQ25792_REG_VBAT_ADC 0x3BU
#define BQ25792_REG_FAULT_STATUS_0 0x20U
#define BQ25792_REG_FAULT_STATUS_1 0x21U
#define BQ25792_REG_CHARGER_STATUS_0 0x1BU
#define BQ25792_REG_CHARGER_STATUS_1 0x1CU
#define BQ25792_REG_CHARGER_STATUS_2 0x1DU
#define BQ25792_REG_CHARGER_STATUS_3 0x1EU
#define BQ25792_REG_CHARGER_STATUS_4 0x1FU
#define BQ25792_REG_CHARGER_FLAG_0 0x22U
#define BQ25792_REG_CHARGER_FLAG_1 0x23U
#define BQ25792_REG_CHARGER_FLAG_2 0x24U
#define BQ25792_REG_CHARGER_FLAG_3 0x25U
#define BQ25792_REG_FAULT_FLAG_0 0x26U
#define BQ25792_REG_FAULT_FLAG_1 0x27U
#define BQ25792_REG_CHARGER_MASK_0 0x28U
#define BQ25792_REG_CHARGER_MASK_1 0x29U
#define BQ25792_REG_CHARGER_MASK_2 0x2AU
#define BQ25792_REG_CHARGER_MASK_3 0x2BU
#define BQ25792_REG_FAULT_MASK_0 0x2CU
#define BQ25792_REG_FAULT_MASK_1 0x2DU

#define BQ25792_CHARGER_MASK_0 0x36U
#define BQ25792_CHARGER_MASK_1 0x6BU
#define BQ25792_CHARGER_MASK_2 0x60U /* ADC_DONE_MASK=1 at bit5; ADC_DONE is REG2A/0x2A */
#define BQ25792_CHARGER_MASK_3 0x16U
#define BQ25792_FAULT_MASK_0 0x80U
#define BQ25792_FAULT_MASK_1 0x0BU

static uint8_t g_bq25792_connected = 0U;
static volatile uint8_t g_bq25792_interrupt_pending = 0U;
static uint8_t g_bq25792_fault = 0U;
static uint8_t g_bq25792_read_fail_count = 0U;
static BQ25792_Status_t g_bq25792_status;

static uint8_t BQ25792_Read8(uint8_t reg, uint8_t *value)
{
  if (HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(BQ25792_I2C_ADDRESS_7BIT << 1U),
                       reg, I2C_MEMADD_SIZE_8BIT, value, 1U, 50U) != HAL_OK)
  {
    (void)I2C1_RecoverBus();
    return 0U;
  }
  return 1U;
}

static uint8_t BQ25792_Write8(uint8_t reg, uint8_t value)
{
  if (HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(BQ25792_I2C_ADDRESS_7BIT << 1U),
                        reg, I2C_MEMADD_SIZE_8BIT, &value, 1U, 50U) != HAL_OK)
  {
    (void)I2C1_RecoverBus();
    return 0U;
  }
  return 1U;
}

static uint8_t BQ25792_Write16(uint8_t reg, uint16_t value)
{
  uint8_t bytes[2];

  bytes[0] = (uint8_t)((value >> 8U) & 0xFFU);
  bytes[1] = (uint8_t)(value & 0xFFU);
  if (HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(BQ25792_I2C_ADDRESS_7BIT << 1U),
                         reg, I2C_MEMADD_SIZE_8BIT, bytes, 2U, 50U) != HAL_OK)
  {
    (void)I2C1_RecoverBus();
    return 0U;
  }
  return 1U;
}

static uint8_t BQ25792_Read16(uint8_t reg, uint16_t *value)
{
  uint8_t bytes[2];

  if (value == NULL ||
      HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(BQ25792_I2C_ADDRESS_7BIT << 1U),
                       reg, I2C_MEMADD_SIZE_8BIT, bytes, 2U, 50U) != HAL_OK)
  {
    (void)I2C1_RecoverBus();
    return 0U;
  }
  *value = (uint16_t)(((uint16_t)bytes[0] << 8U) | bytes[1]);
  return 1U;
}

uint8_t BQ25792_Init(void)
{
  uint8_t control_1;
  uint8_t part_info;

  g_bq25792_read_fail_count = 0U;
  g_bq25792_connected = BQ25792_Read8(0x48U, &part_info);
  if (!g_bq25792_connected)
  {
    return 0U;
  }
  if (!BQ25792_Read8(BQ25792_REG_CHARGER_CONTROL_1, &control_1))
  {
    g_bq25792_connected = 0U;
    return 0U;
  }
  control_1 &= (uint8_t)~0x07U;
  if (!BQ25792_Write8(BQ25792_REG_CHARGER_CONTROL_1, control_1))
  {
    g_bq25792_connected = 0U;
    return 0U;
  }
  if (!BQ25792_SetOTGEnabled(0U))
  {
    g_bq25792_connected = 0U;
    return 0U;
  }
  if (!BQ25792_Write8(BQ25792_REG_ADC_CONTROL, 0x80U) ||
      !BQ25792_Write8(BQ25792_REG_ADC_DISABLE_0, 0x00U) ||
      !BQ25792_Write8(BQ25792_REG_CHARGER_MASK_0, BQ25792_CHARGER_MASK_0) ||
      !BQ25792_Write8(BQ25792_REG_CHARGER_MASK_1, BQ25792_CHARGER_MASK_1) ||
      !BQ25792_Write8(BQ25792_REG_CHARGER_MASK_2, BQ25792_CHARGER_MASK_2) ||
      !BQ25792_Write8(BQ25792_REG_CHARGER_MASK_3, BQ25792_CHARGER_MASK_3) ||
      !BQ25792_Write8(BQ25792_REG_FAULT_MASK_0, BQ25792_FAULT_MASK_0) ||
      !BQ25792_Write8(BQ25792_REG_FAULT_MASK_1, BQ25792_FAULT_MASK_1))
  {
    g_bq25792_connected = 0U;
    return 0U;
  }
  if (!BQ25792_SetChargeEnabled(0U))
  {
    g_bq25792_connected = 0U;
    return 0U;
  }
  g_bq25792_read_fail_count = 0U;
  (void)BQ25792_ProcessInterrupt();
  return 1U;
}

uint8_t BQ25792_SetOTGEnabled(uint8_t enabled)
{
  uint8_t control;
  if (!BQ25792_Read8(BQ25792_REG_CHARGER_CONTROL_3, &control))
  {
    return 0U;
  }
  if (enabled != 0U)
  {
    control |= 0x40U;
  }
  else
  {
    control &= (uint8_t)~0x40U;
  }
  return BQ25792_Write8(BQ25792_REG_CHARGER_CONTROL_3, control);
}

uint8_t BQ25792_IsConnected(void)
{
  return g_bq25792_connected;
}

void BQ25792_NotifyInterrupt(void)
{
  g_bq25792_interrupt_pending = 1U;
}

uint8_t BQ25792_InterruptPending(void)
{
  return g_bq25792_interrupt_pending;
}

uint8_t BQ25792_ProcessInterrupt(void)
{
  BQ25792_Status_t next = {0};
  uint8_t reason = 0U;

  g_bq25792_interrupt_pending = 0U;
  if (!BQ25792_Read8(BQ25792_REG_FAULT_STATUS_0, &next.fault_status0) ||
      !BQ25792_Read8(BQ25792_REG_FAULT_STATUS_1, &next.fault_status1) ||
      !BQ25792_Read8(BQ25792_REG_CHARGER_STATUS_0, &next.charger_status0) ||
      !BQ25792_Read8(BQ25792_REG_CHARGER_STATUS_1, &next.charger_status1) ||
      !BQ25792_Read8(BQ25792_REG_CHARGER_STATUS_2, &next.charger_status2) ||
      !BQ25792_Read8(BQ25792_REG_CHARGER_STATUS_3, &next.charger_status3) ||
      !BQ25792_Read8(BQ25792_REG_CHARGER_STATUS_4, &next.charger_status4) ||
      !BQ25792_Read8(BQ25792_REG_CHARGER_FLAG_0, &next.charger_flag0) ||
      !BQ25792_Read8(BQ25792_REG_CHARGER_FLAG_1, &next.charger_flag1) ||
      !BQ25792_Read8(BQ25792_REG_CHARGER_FLAG_2, &next.charger_flag2) ||
      !BQ25792_Read8(BQ25792_REG_CHARGER_FLAG_3, &next.charger_flag3) ||
      !BQ25792_Read8(BQ25792_REG_FAULT_FLAG_0, &next.fault_flag0) ||
      !BQ25792_Read8(BQ25792_REG_FAULT_FLAG_1, &next.fault_flag1))
  {
    return 0U;
  }

  if ((next.fault_status0 & 0x40U) != 0U) reason |= BQ25792_FAULT_VBUS_OVP;
  if ((next.fault_status0 & 0x10U) != 0U) reason |= BQ25792_FAULT_IBUS_OCP;
  if ((next.fault_status0 & 0x08U) != 0U) reason |= BQ25792_FAULT_IBAT_OCP;
  if ((next.charger_status4 & 0x01U) != 0U) reason |= BQ25792_FAULT_TS_HOT;
  if ((next.charger_status4 & 0x08U) != 0U) reason |= BQ25792_FAULT_TS_COLD;
  if ((next.fault_status1 & 0x04U) != 0U) reason |= BQ25792_FAULT_TSHUT;
  if ((((next.fault_status0 & 0x27U) != 0U) ||
       ((next.fault_status1 & 0xF0U) != 0U)))
  {
    reason |= BQ25792_FAULT_OTHER;
  }

  next.fault_reason_mask = reason;
  g_bq25792_status = next;
  g_bq25792_fault = (reason != 0U) ? 1U : 0U;
  return 1U;
}

uint8_t BQ25792_HasFault(void)
{
  return g_bq25792_fault;
}

uint8_t BQ25792_GetFaultReason(void)
{
  return g_bq25792_status.fault_reason_mask;
}

uint8_t BQ25792_VbusPresent(void)
{
  return (uint8_t)((g_bq25792_status.charger_status0 & 0x01U) != 0U);
}

uint8_t BQ25792_GetChargeStatus(void)
{
  return (uint8_t)((g_bq25792_status.charger_status1 >> 5U) & 0x07U);
}

void BQ25792_GetStatus(BQ25792_Status_t *status)
{
  if (status != NULL)
  {
    *status = g_bq25792_status;
  }
}

static float BQ25792_DecodeSignedMilliamp(uint16_t raw)
{
  if ((raw & 0x8000U) != 0U)
  {
    return -(float)(0x10000UL - (uint32_t)raw) / 1000.0f;
  }
  return (float)raw / 1000.0f;
}

uint8_t BQ25792_ReadMeasurements(float *vbus_v, float *ibus_a,
                                 float *ibat_a, float *vbat_v)
{
  uint16_t vbus;
  uint16_t vbat;
  uint16_t ibus_raw;
  uint16_t ibat_raw;

  if (vbus_v == NULL || ibus_a == NULL || ibat_a == NULL ||
      vbat_v == NULL ||
      !g_bq25792_connected)
  {
    return 0U;
  }
  if (!BQ25792_Read16(BQ25792_REG_VBUS_ADC, &vbus) ||
      !BQ25792_Read16(BQ25792_REG_IBUS_ADC, &ibus_raw) ||
      !BQ25792_Read16(BQ25792_REG_IBAT_ADC, &ibat_raw) ||
      !BQ25792_Read16(BQ25792_REG_VBAT_ADC, &vbat))
  {
    if (g_bq25792_read_fail_count < 255U)
    {
      g_bq25792_read_fail_count++;
    }
    if (g_bq25792_read_fail_count >= 3U)
    {
      g_bq25792_connected = 0U;
    }
    return 0U;
  }
  g_bq25792_read_fail_count = 0U;
  *vbus_v = (float)vbus / 1000.0f;
  *ibus_a = BQ25792_DecodeSignedMilliamp(ibus_raw);
  *ibat_a = BQ25792_DecodeSignedMilliamp(ibat_raw);
  *vbat_v = (float)vbat / 1000.0f;
  return 1U;
}

uint8_t BQ25792_SetChargeEnabled(uint8_t enabled)
{
  uint8_t control;

  if (!BQ25792_Read8(BQ25792_REG_CHARGER_CONTROL_0, &control))
  {
    return 0U;
  }
  if (enabled != 0U)
  {
    control |= 0x20U;
  }
  else
  {
    control &= (uint8_t)~0x20U;
  }
  return BQ25792_Write8(BQ25792_REG_CHARGER_CONTROL_0, control);
}

uint8_t BQ25792_SetChargeVoltageMv(uint16_t voltage_mv)
{
  uint16_t code;

  if (voltage_mv < 3000U) voltage_mv = 3000U;
  if (voltage_mv > 18800U) voltage_mv = 18800U;
  code = voltage_mv / 10U;
  return BQ25792_Write16(BQ25792_REG_CHARGE_VOLTAGE, code & 0x07FFU);
}

uint8_t BQ25792_SetChargeCurrentMa(uint16_t current_ma)
{
  uint16_t code;

  if (current_ma < 50U) current_ma = 50U;
  if (current_ma > 5000U) current_ma = 5000U;
  code = (uint16_t)((current_ma + 5U) / 10U);
  return BQ25792_Write16(BQ25792_REG_CHARGE_CURRENT, code & 0x01FFU);
}

uint8_t BQ25792_SetInputCurrentLimitMa(uint16_t current_ma)
{
  uint16_t code;

  if (current_ma < 100U) current_ma = 100U;
  if (current_ma > 3300U) current_ma = 3300U;
  code = current_ma / 10U;
  return BQ25792_Write16(BQ25792_REG_INPUT_CURRENT, code & 0x01FFU);
}

uint8_t BQ25792_SetInputVoltageLimitMv(uint16_t voltage_mv)
{
  if (voltage_mv < 3600U) voltage_mv = 3600U;
  if (voltage_mv > 22000U) voltage_mv = 22000U;
  return BQ25792_Write8(BQ25792_REG_INPUT_VOLTAGE,
                        (uint8_t)(voltage_mv / 100U));
}

uint8_t BQ25792_SetCellCount(uint8_t cell_count)
{
  uint8_t control;
  if (cell_count < 1U || cell_count > 4U)
  {
    return 0U;
  }
  if (!BQ25792_Read8(BQ25792_REG_RECHARGE_CONTROL, &control))
  {
    return 0U;
  }
  control = (uint8_t)((control & 0x3FU) |
                      ((uint8_t)(cell_count - 1U) << 6U));
  return BQ25792_Write8(BQ25792_REG_RECHARGE_CONTROL, control);
}

uint8_t BQ25792_SetVsysMinMv(uint16_t voltage_mv)
{
  uint16_t code;
  if (voltage_mv < 2500U)
  {
    voltage_mv = 2500U;
  }
  if (voltage_mv > 16000U)
  {
    voltage_mv = 16000U;
  }
  code = (uint16_t)((voltage_mv - 2500U) / 250U);
  return BQ25792_Write8(BQ25792_REG_MIN_SYS_VOLTAGE,
                        (uint8_t)(code & 0x3FU));
}

uint8_t BQ25792_CellCountForVoltage(uint16_t target_voltage_mv)
{
  if (target_voltage_mv > 0U && target_voltage_mv < 3000U)
  {
    return 1U;
  }
  if (target_voltage_mv >= 3000U && target_voltage_mv <= 4990U)
  {
    return 1U;
  }
  if (target_voltage_mv >= 5000U && target_voltage_mv <= 9990U)
  {
    return 2U;
  }
  if (target_voltage_mv >= 10000U && target_voltage_mv <= 13990U)
  {
    return 3U;
  }
  if (target_voltage_mv >= 14000U && target_voltage_mv <= 18800U)
  {
    return 4U;
  }
  return 0U;
}

uint8_t BQ25792_ConfigureCharging(uint8_t cell_count,
                                  uint16_t target_voltage_mv,
                                  uint16_t charge_current_ma,
                                  uint16_t input_current_ma,
                                  uint16_t vsysmin_mv)
{
  uint16_t voltage_readback;
  uint16_t current_readback;
  uint16_t target_voltage_code;
  uint16_t target_current_code;
  uint16_t effective_current_ma = charge_current_ma;
  uint16_t effective_voltage_mv = target_voltage_mv;

  if (BQ25792_CellCountForVoltage(target_voltage_mv) != cell_count)
  {
    return 0U;
  }
  if (!BQ25792_SetCellCount(cell_count))
  {
    return 0U;
  }
  if (effective_voltage_mv > 0U && effective_voltage_mv < 3000U)
  {
    effective_voltage_mv = 3000U;
  }
  if (!BQ25792_SetVsysMinMv(vsysmin_mv) ||
      !BQ25792_SetChargeVoltageMv(effective_voltage_mv) ||
      !BQ25792_SetChargeCurrentMa(charge_current_ma) ||
      !BQ25792_SetInputCurrentLimitMa(input_current_ma))
  {
    return 0U;
  }

  if (!BQ25792_Read16(BQ25792_REG_CHARGE_VOLTAGE, &voltage_readback) ||
      !BQ25792_Read16(BQ25792_REG_CHARGE_CURRENT, &current_readback))
  {
    return 0U;
  }
  target_voltage_code = (uint16_t)(effective_voltage_mv / 10U);
  if (effective_current_ma < 50U)
  {
    effective_current_ma = 50U;
  }
  if (effective_current_ma > 5000U)
  {
    effective_current_ma = 5000U;
  }
  target_current_code = (uint16_t)((effective_current_ma + 5U) / 10U);
  return ((((voltage_readback >> 11U) == 0U) &&
           ((voltage_readback & 0x07FFU) ==
            (target_voltage_code & 0x07FFU))) &&
          ((current_readback >> 9U) == 0U) &&
          ((current_readback & 0x01FFU) ==
           (target_current_code & 0x01FFU))) ? 1U : 0U;
}
