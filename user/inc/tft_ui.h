#ifndef USER_INC_TFT_UI_H_
#define USER_INC_TFT_UI_H_ // 中文说明：TFT界面头文件的包含保护宏

#include <stdint.h>
#include "main.h"
#include "encoder.h"

/*
 * tft_ui.h
 * ------------------------------------------------------------
 * 用户界面与数据模型定义。
 *
 * 该模块将显示层、菜单参数、状态反馈与 Flash 持久化数据统一成
 * 一个清晰接口。上层逻辑通过 TftUi_Settings、TftUi_Task() 和
 * 各类 Set/Get API 更新界面，而无需直接接触底层屏幕驱动细节。
 */

#define TFT_UI_MENU_ITEMS 13 // 中文说明：TFT菜单项的数量

/* 界面当前页面及工作状态，用于在控制逻辑与显示层之间同步状态。 */
typedef enum
{
  TFT_UI_SCREEN_HOME = 0,
  TFT_UI_SCREEN_MENU = 1,
  TFT_UI_SCREEN_CALIBRATION = 2
} TftUiScreen_t;  // 中文说明：界面页面枚举类型

typedef enum
{
  TFT_UI_STATE_READY = 0,
  TFT_UI_STATE_CHARGING = 1,
  TFT_UI_STATE_BALANCING = 2,
  TFT_UI_STATE_WELDING = 3
} TftUiWorkState_t;  // 中文说明：界面工作状态枚举类型

typedef enum
{
  TFT_UI_SAFETY_ALERT_CONTROL = 0,
  TFT_UI_SAFETY_ALERT_COUNT
} TftUiSafetyAlertSource_t;  // 中文说明：安全警告来源枚举类型

/* 脉冲/间隔单位为 ms；触发等待以 100 ms 为一个计数单位。 */
typedef struct
{
  uint16_t pulse1_ms;  // 中文说明：第一路点焊脉冲宽度（毫秒）
  uint16_t pulse2_ms;  // 中文说明：第二路点焊脉冲宽度（毫秒）
  uint16_t interval_ms;  // 中文说明：两路点焊脉冲之间的间隔（毫秒）
  uint16_t trigger_time_100ms;  // 中文说明：触发后等待点焊的时间（以100毫秒为单位）
  uint8_t capacitor_series;  // 中文说明：电容串联节数
  float cell_voltage;  // 中文说明：单体电容额定或目标电压（伏特）
  float balance_delta_v;  // 中文说明：允许的均衡电压差（伏特）
  float charge_current_a;  // 中文说明：恒流充电目标电流（安培）
  uint8_t charge_enable;  // 中文说明：充电功能是否启用
  uint8_t brightness_percent;  // 中文说明：屏幕亮度百分比
} TftUiSettings_t;  // 中文说明：界面参数设置结构

typedef enum
{
  TFT_UI_CALIBRATION_CAPACITY = 0,
  TFT_UI_CALIBRATION_VOLTAGE_DROP
} TftUiCalibrationType_t;  // 中文说明：校准项目枚举类型

typedef struct
{
  float capacitance_f;  // 中文说明：校准得到的电容量（法拉）
  float voltage_drop_v;  // 中文说明：校准得到的焊接压降基准（伏特）
} TftUiCalibrationData_t;  // 中文说明：校准数据结构

void TftUi_Init(void);
/* 在主循环中调用：处理消息超时、定时刷新和界面重绘。 */
void TftUi_Task(void);
void TftUi_ShowHome(void);
void TftUi_ShowMenu(void);
void TftUi_SetScreen(TftUiScreen_t screen);
void TftUi_SetWorkState(TftUiWorkState_t state);
TftUiWorkState_t TftUi_GetWorkState(void);
void TftUi_GetSettings(TftUiSettings_t *settings);
void TftUi_SetCounters(uint32_t total_count, uint32_t session_count);
void TftUi_GetCounters(uint32_t *total_count, uint32_t *session_count);
uint16_t TftUi_GetTriggerTime100ms(void);
void TftUi_NotifyMessage(const char *msg, uint16_t duration_ms);
void TftUi_SetSafetyAlert(TftUiSafetyAlertSource_t source, uint8_t active, const char *msg);
void TftUi_ProcessEncoderEvent(EncoderEvent_t event);
void TftUi_ProcessClick(void);
void TftUi_DrawHome(void);
void TftUi_DrawMenu(void);
void TftUi_RefreshDisplay(void);
uint32_t TftUi_LoadPersistentCount(void);
void TftUi_SavePersistentCount(uint32_t total_count);
uint8_t TftUi_SavePendingCount(void);
void TftUi_SetWeldEnergy(float energy_j);
void TftUi_SetCalibrationStatus(const char *status);
void TftUi_SetCalibrationActive(uint8_t active);
void TftUi_LoadCalibrationData(TftUiCalibrationData_t *data);
uint8_t TftUi_SaveCalibrationData(const TftUiCalibrationData_t *data);

#endif /* USER_INC_TFT_UI_H_ */
