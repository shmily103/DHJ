#ifndef USER_INC_POWER_MGR_H_
#define USER_INC_POWER_MGR_H_ // 中文说明：电源管理头文件的包含保护宏

#include <stdint.h>

/*
 * power_mgr.h
 * ------------------------------------------------------------
 * 电源管理模块。它负责把输入电源、CH224A 协商、BQ25792测量与充电
 * 控制逻辑组织在一起，确保设备在不同外部供电条件下都能安全工作。
 *
 * 这个模块对上层暴露的是状态机和控制接口，而不是原始寄存器细节。
 * 这样 UI 和控制逻辑可以对“是否有有效输入、当前是 CC/CV 还是已完成”
 * 等高层状态进行判断，而无需关心协议和硬件细节。
 */

#define POWER_MGR_STATUS_CH224A_PRESENT 0x01U // 中文说明：CH224A设备已连接状态位
#define POWER_MGR_STATUS_BQ25792_PRESENT 0x02U // 中文说明：BQ25792设备已连接状态位
#define POWER_MGR_STATUS_INPUT_VALID    0x08U // 中文说明：输入电源测量有效状态位
typedef enum
{
  POWER_MGR_CHARGE_DISABLED = 0,
  POWER_MGR_CHARGE_WAIT_SOURCE,
  POWER_MGR_CHARGE_NEGOTIATING,
  POWER_MGR_CHARGE_CC,
  POWER_MGR_CHARGE_CV,
  POWER_MGR_CHARGE_COMPLETE
} PowerMgr_ChargeState_t;  // 中文说明：充电状态枚举类型

typedef struct
{
  uint8_t status_mask;  // 中文说明：状态标志位掩码
  float input_voltage_v;  // 中文说明：输入电压（伏特）
  float input_current_a;  // 中文说明：输入电流（安培）
  float charge_power_w;  // 中文说明：超级电容端充电功率（瓦特）
  float source_max_current_a;  // 中文说明：供电端允许的最大电流（安培）
  uint16_t selected_voltage_mv;  // 中文说明：当前请求的固定PDO电压（毫伏）
  uint8_t ch224a_connected;  // 中文说明：CH224A供电协议芯片是否连接
  uint8_t bq25792_connected;  // 中文说明：BQ25792充电芯片是否连接
  uint8_t measurement_valid;  // 中文说明：最近一次电压、电流和功率测量是否有效
  uint8_t source_current_valid;  // 中文说明：供电端电流能力是否有效
  uint32_t measurement_tick_ms;  // 中文说明：最近一次有效测量时刻（毫秒）
  PowerMgr_ChargeState_t charge_state;  // 中文说明：当前充电状态机阶段
} PowerMgr_Status_t;  // 中文说明：电源管理状态结构

void PowerMgr_Init(void);
void PowerMgr_Task(void);
void PowerMgr_ChargeTask(void);
uint8_t PowerMgr_IsInputValid(void);
float PowerMgr_GetInputVoltageV(void);
float PowerMgr_GetInputCurrentA(void);
uint8_t PowerMgr_GetStatusMask(void);
void PowerMgr_GetStatus(PowerMgr_Status_t *status);
uint8_t PowerMgr_StartCalibrationCharge(float target_voltage_v, float current_a);
void PowerMgr_StopCalibrationCharge(void);
void PowerMgr_SetCalibrationMode(uint8_t active);
void PowerMgr_SetWeldInhibit(uint8_t active);

#endif /* USER_INC_POWER_MGR_H_ */
