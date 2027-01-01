#ifndef USER_INC_BQ25792_H_
#define USER_INC_BQ25792_H_

#include <stdint.h>

#define BQ25792_FAULT_VBUS_OVP    0x01U
#define BQ25792_FAULT_VBUS_UVP    0x02U /* Reserved: normal VBUS removal is an event, not a fault */
#define BQ25792_FAULT_IBUS_OCP    0x04U
#define BQ25792_FAULT_IBAT_OCP    0x08U
#define BQ25792_FAULT_TS_HOT      0x10U
#define BQ25792_FAULT_TS_COLD     0x20U
#define BQ25792_FAULT_TSHUT       0x40U
#define BQ25792_FAULT_OTHER       0x80U

typedef struct
{
  uint8_t fault_status0;
  uint8_t fault_status1;
  uint8_t fault_flag0;
  uint8_t fault_flag1;
  uint8_t charger_status0;
  uint8_t charger_status1;
  uint8_t charger_status2;
  uint8_t charger_status3;
  uint8_t charger_status4;
  uint8_t charger_flag0;
  uint8_t charger_flag1;
  uint8_t charger_flag2;
  uint8_t charger_flag3;
  uint8_t fault_reason_mask;
} BQ25792_Status_t;

uint8_t BQ25792_Init(void);
uint8_t BQ25792_SetChargeEnabled(uint8_t enabled);
uint8_t BQ25792_SetOTGEnabled(uint8_t enabled);
uint8_t BQ25792_SetChargeVoltageMv(uint16_t voltage_mv);
uint8_t BQ25792_SetChargeCurrentMa(uint16_t current_ma);
uint8_t BQ25792_SetInputCurrentLimitMa(uint16_t current_ma);
uint8_t BQ25792_SetInputVoltageLimitMv(uint16_t voltage_mv);
uint8_t BQ25792_SetCellCount(uint8_t cell_count);
uint8_t BQ25792_SetVsysMinMv(uint16_t voltage_mv);
uint8_t BQ25792_CellCountForVoltage(uint16_t target_voltage_mv);
uint8_t BQ25792_ConfigureCharging(uint8_t cell_count,
                                   uint16_t target_voltage_mv,
                                   uint16_t charge_current_ma,
                                   uint16_t input_current_ma,
                                   uint16_t vsysmin_mv);
uint8_t BQ25792_ReadMeasurements(float *vbus_v, float *ibus_a,
                                float *ibat_a, float *vbat_v);
uint8_t BQ25792_IsConnected(void);
void BQ25792_NotifyInterrupt(void);
uint8_t BQ25792_InterruptPending(void);
uint8_t BQ25792_ProcessInterrupt(void);
uint8_t BQ25792_HasFault(void);
uint8_t BQ25792_GetFaultReason(void);
uint8_t BQ25792_VbusPresent(void);
uint8_t BQ25792_GetChargeStatus(void);
void BQ25792_GetStatus(BQ25792_Status_t *status);

#endif
