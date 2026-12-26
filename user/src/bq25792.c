#include "bq25792.h"
#include "i2c.h"

#define BQ25792_I2C_ADDRESS_7BIT 0x6BU

#define BQ25792_REG_MIN_SYS_VOLTAGE 0x00U
#define BQ25792_REG_CHARGE_VOLTAGE  0x01U
#define BQ25792_REG_CHARGE_CURRENT  0x03U
#define BQ25792_REG_INPUT_VOLTAGE   0x05U
#define BQ25792_REG_INPUT_CURRENT   0x06U
#define BQ25792_REG_CHARGER_CONTROL_0 0x0FU
#define BQ25792_REG_CHARGER_CONTROL_1 0x10U
#define BQ25792_REG_ADC_CONTROL 0x2EU
#define BQ25792_REG_ADC_DISABLE_0 0x2FU
#define BQ25792_REG_IBUS_ADC 0x31U
#define BQ25792_REG_IBAT_ADC 0x33U
#define BQ25792_REG_VBUS_ADC 0x35U
#define BQ25792_REG_FAULT_STATUS_0 0x20U
#define BQ25792_REG_FAULT_STATUS_1 0x21U
#define BQ25792_REG_FAULT_FLAG_0 0x26U
#define BQ25792_REG_FAULT_FLAG_1 0x27U

static uint8_t g_bq25792_connected = 0U;
static volatile uint8_t g_bq25792_interrupt_pending = 0U;
static uint8_t g_bq25792_fault = 0U;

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
  if (!BQ25792_Write8(BQ25792_REG_ADC_CONTROL, 0x80U) ||
      !BQ25792_Write8(BQ25792_REG_ADC_DISABLE_0, 0x00U))
  {
    g_bq25792_connected = 0U;
    return 0U;
  }
  return BQ25792_SetChargeEnabled(0U);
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
  uint8_t flag0;
  uint8_t flag1;
  uint8_t status0;
  uint8_t status1;

  g_bq25792_interrupt_pending = 0U;
  if (!BQ25792_Read8(BQ25792_REG_FAULT_FLAG_0, &flag0) ||
      !BQ25792_Read8(BQ25792_REG_FAULT_FLAG_1, &flag1) ||
      !BQ25792_Read8(BQ25792_REG_FAULT_STATUS_0, &status0) ||
      !BQ25792_Read8(BQ25792_REG_FAULT_STATUS_1, &status1))
  {
    g_bq25792_fault = 1U;
    return 0U;
  }

  if ((flag0 != 0U) || (flag1 != 0U) ||
      (status0 != 0U) || (status1 != 0U))
  {
    g_bq25792_fault = 1U;
  }
  else
  {
    g_bq25792_fault = 0U;
  }
  return 1U;
}

uint8_t BQ25792_HasFault(void)
{
  return g_bq25792_fault;
}

uint8_t BQ25792_ReadMeasurements(float *vbus_v, float *ibus_a, float *ibat_a)
{
  uint16_t vbus;
  uint16_t ibus_raw;
  uint16_t ibat_raw;

  if (vbus_v == NULL || ibus_a == NULL || ibat_a == NULL ||
      !g_bq25792_connected)
  {
    return 0U;
  }
  if (!BQ25792_Read16(BQ25792_REG_VBUS_ADC, &vbus) ||
      !BQ25792_Read16(BQ25792_REG_IBUS_ADC, &ibus_raw) ||
      !BQ25792_Read16(BQ25792_REG_IBAT_ADC, &ibat_raw))
  {
    g_bq25792_connected = 0U;
    return 0U;
  }
  *vbus_v = (float)vbus / 1000.0f;
  *ibus_a = (ibus_raw & 0x8000U) ?
            -(float)((uint16_t)(~ibus_raw + 1U)) / 1000.0f :
            (float)ibus_raw / 1000.0f;
  *ibat_a = (ibat_raw & 0x8000U) ?
            -(float)((uint16_t)(~ibat_raw + 1U)) / 1000.0f :
            (float)ibat_raw / 1000.0f;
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
  code = current_ma / 10U;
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
