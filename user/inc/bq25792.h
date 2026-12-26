#ifndef USER_INC_BQ25792_H_
#define USER_INC_BQ25792_H_

#include <stdint.h>

uint8_t BQ25792_Init(void);
uint8_t BQ25792_SetChargeEnabled(uint8_t enabled);
uint8_t BQ25792_SetChargeVoltageMv(uint16_t voltage_mv);
uint8_t BQ25792_SetChargeCurrentMa(uint16_t current_ma);
uint8_t BQ25792_SetInputCurrentLimitMa(uint16_t current_ma);
uint8_t BQ25792_SetInputVoltageLimitMv(uint16_t voltage_mv);
uint8_t BQ25792_ReadMeasurements(float *vbus_v, float *ibus_a, float *ibat_a);
uint8_t BQ25792_IsConnected(void);
void BQ25792_NotifyInterrupt(void);
uint8_t BQ25792_InterruptPending(void);
uint8_t BQ25792_ProcessInterrupt(void);
uint8_t BQ25792_HasFault(void);

#endif
