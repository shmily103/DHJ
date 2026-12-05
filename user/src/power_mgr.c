#include "power_mgr.h"
#include <stddef.h>
#include "ch224a.h"
#include "control.h"
#include "ina226.h"
#include "tim.h"
#include "tft_ui.h"

/*
 * power_mgr.c
 * ------------------------------------------------------------
 * 电源管理状态机实现。
 *
 * 这个模块把外部输入源、CH224A 协商、INA226 采样和输出使能一起
 * 组织成一个统一的 charge state machine。系统中所有的充电、
 * 停止、过压判断和校准相关逻辑，最终都要流经这里，使得安全
 * 策略集中、易于维护并减少各模块直接干扰。
 */

#define POWER_MGR_SAMPLE_PERIOD_MS          20U     // 中文说明：INA226采样周期（毫秒）
#define POWER_MGR_DETECT_PERIOD_MS         100U     // 中文说明：CH224A设备检测周期（毫秒）
#define POWER_MGR_DISCONNECTED_RETRY_MS   1000U     // 中文说明：电源未连接时的CH224A重试周期（毫秒）
#define POWER_MGR_PPS_DETECTION_TIMEOUT_MS 1000U    // 中文说明：等待PPS协议电源就绪的超时时间（毫秒）
#define POWER_MGR_DEVICE_RETRY_PERIOD_MS  1000U     // 中文说明：INA226设备重试初始化周期（毫秒）
#define POWER_MGR_NEGATIVE_CURRENT_MS      100U     // 中文说明：负电流持续判定时间（毫秒）
#define POWER_MGR_MEASUREMENT_MAX_AGE_MS   100U     // 中文说明：测量数据有效的最长保留时间（毫秒）
#define POWER_MGR_PPS_STABILITY_TIMEOUT_MS  2000U    // 中文说明：PPS电压稳定确认超时时间（毫秒）
#define POWER_MGR_PPS_STABILITY_SAMPLE_COUNT 5U      // 中文说明：判定PPS稳定所需的连续采样数
#define POWER_MGR_PPS_STABILITY_SPREAD_V     0.10f   // 中文说明：稳定采样窗口允许的最大电压跨度（伏特）
#define POWER_MGR_PPS_STABILITY_RETRY_COUNT  3U      // 中文说明：PPS稳定确认失败后的重协商次数
#define POWER_MGR_PPS_RAMP_PERIOD_MS       500U     // 中文说明：PPS电压爬坡调节周期（毫秒）
#define POWER_MGR_CURRENT_DEADBAND_A       0.10f    // 中文说明：PPS电流调节死区（安培）
#define POWER_MGR_MAX_PPS_APDOS (CH224A_POWER_DATA_SIZE / 4U) // 中文说明：PPS能力档位的最大数量
#define POWER_MGR_SOURCE_CURRENT_MARGIN     0.85f   // 中文说明：电源最大电流的安全裕量系数
#define POWER_MGR_SOURCE_OVERCURRENT_MARGIN 0.95f   // 中文说明：过流保护阈值相对源最大电流的系数
#define POWER_MGR_COMPLETE_RECHARGE_HYST_V  0.20f   // 中文说明：完成充电后重新充电的电压回差（伏特）
#define POWER_MGR_OVERVOLTAGE_RECOVERY_HYST_V 0.01f // 中文说明：过压恢复判断的电压回差（伏特）
#define POWER_MGR_OVERVOLTAGE_RECOVERY_MS    500U   // 中文说明：单体过压恢复所需的持续时间（毫秒）
#define POWER_MGR_PPS_STEP_MV              100U     // 中文说明：PPS电压调节步进（毫伏）
#define POWER_MGR_HARDWARE_MIN_MV CH224A_PPS_MIN_VOLTAGE_MV // 中文说明：硬件允许的最低PPS电压（毫伏）
#define POWER_MGR_PPS_MAX_MV              11500U    // 中文说明：允许请求的最高PPS电压（毫伏）
#define POWER_MGR_LOW_VOLTAGE_DUTY_PERCENT   10U    // 中文说明：低压模式初始占空比（百分比）
#define POWER_MGR_LOW_VOLTAGE_DUTY_STEP       1U    // 中文说明：低压模式占空比调节步进（百分比）
#define POWER_MGR_LOW_VOLTAGE_SOURCE_MARGIN 0.30f   // 中文说明：低压模式下源电流的安全裕量系数

static PowerMgr_Status_t g_status = {0};  // 中文说明：电源管理模块状态汇总
static uint32_t g_last_sample_ms = 0U;  // 中文说明：上次INA226采样时刻（毫秒）
static uint32_t g_last_detect_ms = 0U;  // 中文说明：上次CH224A探测时刻（毫秒）
static uint32_t g_last_ina_retry_ms = 0U;  // 中文说明：上次INA226重试初始化时刻（毫秒）
static uint32_t g_negative_since_ms = 0U;  // 中文说明：负电流连续出现的起始时刻（毫秒）
static uint32_t g_last_current_sample_ms = 0U;  // 中文说明：上次有效电流采样时刻（毫秒）
static uint32_t g_last_ramp_sample_ms = 0U;  // 中文说明：上次参与PPS爬坡判断的测量时刻（毫秒）
static uint32_t g_pps_request_ms = 0U;  // 中文说明：最近一次PPS电压请求时刻（毫秒）
static uint32_t g_pps_settle_sample_ms = 0U;  // 中文说明：PPS稳定判断的最近采样时刻（毫秒）
static uint32_t g_last_ramp_ms = 0U;  // 中文说明：上次PPS电压爬坡时刻（毫秒）
static uint32_t g_low_voltage_control_sample_ms = 0U;
static uint32_t g_source_connected_since_ms = 0U;  // 中文说明：外部电源接通起始时刻（毫秒）
static uint32_t g_cell_overvoltage_recovery_since_ms = 0U;  // 中文说明：单体过压恢复计时起点（毫秒）
static uint16_t g_initial_voltage_mv = 0U;  // 中文说明：PPS协商开始时的电压（毫伏）
static uint8_t g_charge_output_enabled = 0U;  // 中文说明：充电输出是否已使能
static uint8_t g_weld_inhibit = 0U;  // 中文说明：焊接时是否禁止充电
static uint8_t g_calibration_inhibit = 0U;  // 中文说明：校准期间是否禁止普通充电
static uint8_t g_calibration_charge_active = 0U;  // 中文说明：容量校准充电是否正在进行
static uint8_t g_negotiation_started = 0U;  // 中文说明：PPS协商是否已经开始
static uint8_t g_negative_current_tracking = 0U;  // 中文说明：负电流持续状态是否正在跟踪
static float g_pps_settle_voltage_samples[POWER_MGR_PPS_STABILITY_SAMPLE_COUNT] = {0.0f};
static uint8_t g_pps_settle_voltage_sample_count = 0U;
static uint8_t g_pps_settle_voltage_sample_index = 0U;
static uint8_t g_pps_stability_pending = 0U;
static uint8_t g_pps_stability_retry_count = 0U;
static uint8_t g_pps_stability_failed = 0U;
static uint8_t g_cell_overvoltage_latched = 0U;  // 中文说明：单体过压保护是否已锁存
static uint8_t g_cell_overvoltage_recovery_tracking = 0U;  // 中文说明：单体过压恢复状态是否正在跟踪
static uint8_t g_pps_warning_shown = 0U;  // 中文说明：PPS协议电源警告是否已显示
static uint8_t g_capability_source_state = 0U;  // 中文说明：已解析能力的电源协议状态
static uint8_t g_low_voltage_duty_percent = POWER_MGR_LOW_VOLTAGE_DUTY_PERCENT;
static uint8_t g_low_voltage_duty_active = 0U;
static uint8_t g_low_voltage_control_sample_valid = 0U;
static struct
{
  uint16_t min_voltage_mv;  // 中文说明：最小电压（毫伏）
  uint16_t max_voltage_mv;  // 中文说明：PPS能力档位最高电压（毫伏）
  uint16_t max_current_ma;  // 中文说明：PPS能力档位最大电流（毫安）
} g_pps_capabilities[POWER_MGR_MAX_PPS_APDOS] = {{0U, 0U, 0U}};  // 中文说明：供电端支持的PPS电压和电流能力列表
static uint8_t g_pps_capability_count = 0U;  // 中文说明：有效PPS能力档位数量
static float g_calibration_target_voltage_v = 0.0f;  // 中文说明：校准充电目标电压（伏特）
static float g_calibration_current_a = 0.0f;  // 中文说明：校准充电目标电流（安培）

static void PowerMgr_ResetNegotiation(void);
static void PowerMgr_ApplyChargeOutput(uint8_t enabled);
static void PowerMgr_AdjustLowVoltageDuty(float current_a,
                                          float target_current_a,
                                          uint32_t sample_ms);
static void PowerMgr_ResetPpsStabilitySamples(void);
static uint8_t PowerMgr_IsPpsVoltageStable(void);
static uint8_t PowerMgr_HandlePpsStabilityFailure(void);
static uint8_t PowerMgr_HandlePpsStabilityTimeout(uint32_t now);
static uint8_t PowerMgr_GetPpsCurrentLimitMa(uint16_t voltage_mv,
                                             uint16_t *current_ma);  // 中文说明：当前PPS电流上限输出（毫安）

static void PowerMgr_SetChargeState(PowerMgr_ChargeState_t state)
{
  g_status.charge_state = state;  // 中文说明：当前充电状态机阶段
}

/*
 * PowerMgr_SetChargeOutput
 * ------------------------------------------------------------
 * 控制充电输出使能信号 CH_EN。
 *
 * 这个函数是安全策略的关键出口：
 *   - 当系统允许充电时，开 CH_EN；
 *   - 当出现过压、禁用、保护条件或电源协商失败时，关 CH_EN。
 *
 * 它还会重置一定的协商和负载跟踪状态，确保每次重新打开输出时，
 * 负载状态和历史电流数据从干净状态重新开始。这能避免因历史残留
 * 数据导致错误判断。
 */
static void PowerMgr_SetChargeOutput(uint8_t enabled)
{
  uint8_t next_enabled = (enabled != 0U) ? 1U : 0U;

  /*
   * 点焊逻辑必须拥有最高优先级：任何时候只要焊接互锁处于激活状态，
   * 充电输出都必须被强制关断，并且不能被后续状态机重新打开。
   * 这样可避免焊接脉冲与充电电流/均衡动作竞争，保证脉冲阶段的
   * 供电安全和后续恢复逻辑可在焊接结束后按正常流程继续。
   */
  if (g_weld_inhibit != 0U)
  {
    next_enabled = 0U;  // 中文说明：下一充电输出使能状态
  }

  if (g_charge_output_enabled == next_enabled)
  {
    if (next_enabled == 0U)
    {
      PowerMgr_ResetNegotiation();
    }
    PowerMgr_ApplyChargeOutput(next_enabled);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if (next_enabled == 0U)
  {
    PowerMgr_ResetNegotiation();
  }

  g_charge_output_enabled = next_enabled;  // 中文说明：充电输出是否已使能
  PowerMgr_ApplyChargeOutput(next_enabled);
  g_negative_current_tracking = 0U;  // 中文说明：负电流持续状态是否正在跟踪
  if (next_enabled != 0U)
  {
    g_last_current_sample_ms = g_status.measurement_tick_ms;  // 中文说明：上次有效电流采样时刻（毫秒）
    g_last_ramp_ms = HAL_GetTick();
  }
}

static uint16_t PowerMgr_RoundPpsUp(float voltage_v)
{
  uint32_t voltage_mv = (uint32_t)(voltage_v * 1000.0f + 0.5f);
  uint16_t next_supported_mv = UINT16_MAX;  // 中文说明：下一个可支持的PPS电压（毫伏）
  uint8_t supported = 0U;  // 中文说明：请求电压是否在能力档位范围内
  uint8_t i = 0U;  // 中文说明：循环计数器

  voltage_mv = ((voltage_mv + POWER_MGR_PPS_STEP_MV - 1U) /
                POWER_MGR_PPS_STEP_MV) * POWER_MGR_PPS_STEP_MV;  // 中文说明：用于记录或传递POWER MGR PPS STEP MV相关数据的变量
  if (voltage_mv < POWER_MGR_HARDWARE_MIN_MV)
  {
    voltage_mv = POWER_MGR_HARDWARE_MIN_MV;  // 中文说明：电压值（毫伏）
  }
  if (voltage_mv > POWER_MGR_PPS_MAX_MV)
  {
    voltage_mv = POWER_MGR_PPS_MAX_MV;  // 中文说明：电压值（毫伏）
  }

  for (i = 0U; i < g_pps_capability_count; i++)
  {
    if ((voltage_mv >= g_pps_capabilities[i].min_voltage_mv) &&
        (voltage_mv <= g_pps_capabilities[i].max_voltage_mv))
    {
      supported = 1U;  // 中文说明：请求电压是否在能力档位范围内
      break;
    }
    if ((g_pps_capabilities[i].min_voltage_mv > voltage_mv) &&
        (g_pps_capabilities[i].min_voltage_mv < next_supported_mv))
    {
      next_supported_mv = g_pps_capabilities[i].min_voltage_mv;  // 中文说明：下一个可支持的PPS电压（毫伏）
    }
  }
  if ((supported == 0U) && (next_supported_mv != UINT16_MAX))
  {
    voltage_mv = next_supported_mv;  // 中文说明：电压值（毫伏）
  }
  return (uint16_t)voltage_mv;
}

static uint8_t PowerMgr_GetPpsCurrentLimitMa(uint16_t voltage_mv,
                                             uint16_t *current_ma)
{
  uint8_t i = 0U;  // 中文说明：循环计数器
  uint16_t selected_current_ma = 0U;  // 中文说明：选定电流（毫安）
  uint16_t maximum_current_ma = 0U;  // 中文说明：最大电流（毫安）
  if (current_ma == NULL)
  {
    return 0U;
  }

  for (i = 0U; i < g_pps_capability_count; i++)
  {
    uint16_t capability_current_ma =
        g_pps_capabilities[i].max_current_ma;  // 中文说明：PPS能力档位最大电流（毫安）
    if (capability_current_ma > maximum_current_ma)
    {
      maximum_current_ma = capability_current_ma;  // 中文说明：供电端支持的最大电流（毫安）
    }
    if ((voltage_mv >= g_pps_capabilities[i].min_voltage_mv) &&
        (voltage_mv <= g_pps_capabilities[i].max_voltage_mv) &&
        (capability_current_ma > selected_current_ma))
    {
      selected_current_ma = capability_current_ma;  // 中文说明：目标电压对应的最大电流（毫安）
    }
  }

  if (voltage_mv == 0U)
  {
    selected_current_ma = maximum_current_ma;  // 中文说明：目标电压对应的最大电流（毫安）
  }
  *current_ma = selected_current_ma;  // 中文说明：电流值（毫安）
  return (selected_current_ma != 0U) ? 1U : 0U;
}

static uint8_t PowerMgr_GetCapacitorVoltage(float *voltage_v)
{
  return (uint8_t)((voltage_v != NULL) &&
                   (Control_GetTotalVoltage(voltage_v) != 0U));
}

static uint16_t PowerMgr_GetMinimumPpsVoltageMv(void)
{
  uint16_t minimum_voltage_mv = UINT16_MAX;  // 中文说明：最低电压（毫伏）
  uint8_t i = 0U;  // 中文说明：循环计数器

  for (i = 0U; i < g_pps_capability_count; i++)
  {
    uint16_t capability_min_mv = g_pps_capabilities[i].min_voltage_mv;  // 中文说明：电压数值（毫伏）
    uint16_t capability_max_mv = g_pps_capabilities[i].max_voltage_mv;  // 中文说明：电压数值（毫伏）

    if (capability_min_mv < POWER_MGR_HARDWARE_MIN_MV)
    {
      capability_min_mv = POWER_MGR_HARDWARE_MIN_MV;  // 中文说明：电压数值（毫伏）
    }
    if ((capability_min_mv <= capability_max_mv) &&
        (capability_min_mv < minimum_voltage_mv))
    {
      minimum_voltage_mv = capability_min_mv;  // 中文说明：最低PPS电压（毫伏）
    }
  }

  return (minimum_voltage_mv == UINT16_MAX) ?
         POWER_MGR_HARDWARE_MIN_MV : minimum_voltage_mv;  // 中文说明：最低PPS电压（毫伏）
}

static uint8_t PowerMgr_IsLowVoltageDutyActive(float capacitor_voltage_v)
{
  uint16_t minimum_voltage_mv = PowerMgr_GetMinimumPpsVoltageMv();

  return ((capacitor_voltage_v * 1000.0f) < (float)minimum_voltage_mv) ? 1U : 0U;
}

static void PowerMgr_ApplyChargeOutput(uint8_t enabled)
{
  uint32_t pulse = 0U;  // 中文说明：PWM脉冲占空计数值

  if (enabled != 0U)
  {
    float capacitor_voltage_v = 0.0f;  // 中文说明：电容组实时电压（伏特）
    uint32_t period = (uint32_t)htim2.Init.Period + 1U;

    pulse = period;  // 中文说明：PWM脉冲占空计数值
    if ((PowerMgr_GetCapacitorVoltage(&capacitor_voltage_v) != 0U) &&
        (PowerMgr_IsLowVoltageDutyActive(capacitor_voltage_v) != 0U))
    {
      if (g_low_voltage_duty_active == 0U)
      {
        g_low_voltage_duty_percent = POWER_MGR_LOW_VOLTAGE_DUTY_PERCENT;
        g_low_voltage_control_sample_valid = 0U;
      }
      g_low_voltage_duty_active = 1U;
      pulse = (period * g_low_voltage_duty_percent) / 100U;
    }
    else
    {
      g_low_voltage_duty_active = 0U;
      g_low_voltage_duty_percent = 100U;
      g_low_voltage_control_sample_valid = 0U;
    }
  }
  else
  {
    g_low_voltage_duty_active = 0U;
    g_low_voltage_duty_percent = POWER_MGR_LOW_VOLTAGE_DUTY_PERCENT;
    g_low_voltage_control_sample_valid = 0U;
  }

  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulse);
}

static void PowerMgr_AdjustLowVoltageDuty(float current_a,
                                          float target_current_a,
                                          uint32_t sample_ms)
{
  if ((g_low_voltage_duty_active == 0U) ||
      ((g_low_voltage_control_sample_valid != 0U) &&
       (sample_ms == g_low_voltage_control_sample_ms)))
  {
    return;
  }
  g_low_voltage_control_sample_ms = sample_ms;
  g_low_voltage_control_sample_valid = 1U;

  if (current_a < 0.0f)
  {
    return;
  }
  if (current_a > target_current_a + POWER_MGR_CURRENT_DEADBAND_A)
  {
    if (g_low_voltage_duty_percent > POWER_MGR_LOW_VOLTAGE_DUTY_STEP)
    {
      g_low_voltage_duty_percent =
          (uint8_t)(g_low_voltage_duty_percent -
                    POWER_MGR_LOW_VOLTAGE_DUTY_STEP);
    }
  }
  else if (current_a < target_current_a - POWER_MGR_CURRENT_DEADBAND_A)
  {
    if (g_low_voltage_duty_percent <=
        (100U - POWER_MGR_LOW_VOLTAGE_DUTY_STEP))
    {
      g_low_voltage_duty_percent =
          (uint8_t)(g_low_voltage_duty_percent +
                    POWER_MGR_LOW_VOLTAGE_DUTY_STEP);
    }
  }
  else
  {
    return;
  }

  PowerMgr_ApplyChargeOutput(1U);
}

static void PowerMgr_ResetPpsStabilitySamples(void)
{
  g_pps_settle_sample_ms = 0U;
  g_pps_settle_voltage_sample_count = 0U;
  g_pps_settle_voltage_sample_index = 0U;
}

static uint8_t PowerMgr_IsPpsVoltageStable(void)
{
  float minimum_voltage_v = g_pps_settle_voltage_samples[0];
  float maximum_voltage_v = g_pps_settle_voltage_samples[0];
  uint8_t i = 0U;

  if (g_pps_settle_voltage_sample_count <
      POWER_MGR_PPS_STABILITY_SAMPLE_COUNT)
  {
    return 0U;
  }

  for (i = 1U; i < POWER_MGR_PPS_STABILITY_SAMPLE_COUNT; i++)
  {
    if (g_pps_settle_voltage_samples[i] < minimum_voltage_v)
    {
      minimum_voltage_v = g_pps_settle_voltage_samples[i];
    }
    if (g_pps_settle_voltage_samples[i] > maximum_voltage_v)
    {
      maximum_voltage_v = g_pps_settle_voltage_samples[i];
    }
  }

  return ((maximum_voltage_v - minimum_voltage_v) <=
          POWER_MGR_PPS_STABILITY_SPREAD_V) ? 1U : 0U;
}

/*
 * PowerMgr_RequestPps
 * ------------------------------------------------------------
 * 向 CH224A 发出 PPS 电压请求。
 *
 * 该函数会校验请求值是否合法，并要求其必须是步进 100 mV 的有效
 * 范围值。然后通过 CH224A_RequestPPSVoltage() 将目标值发给供电端，
 * 同时记录请求时间戳和 PPS 设置状态。
 *
 * 若请求失败，会清除协商和稳定判断状态，避免上层认为“已设定
 * 电压”但实际上供电端没接受该要求。
 */
static uint8_t PowerMgr_RequestPps(uint16_t voltage_mv)
{
  if ((voltage_mv < POWER_MGR_HARDWARE_MIN_MV) ||
      (voltage_mv > POWER_MGR_PPS_MAX_MV) ||
      ((voltage_mv % POWER_MGR_PPS_STEP_MV) != 0U))
  {
    return 0U;
  }

  if (CH224A_RequestPPSVoltage(ch224a_dev.i2c_addr, voltage_mv) != HAL_OK)
  {
    g_negotiation_started = 0U;  // 中文说明：PPS协商是否已经开始
    g_pps_stability_pending = 0U;
    PowerMgr_ResetPpsStabilitySamples();
    return 0U;
  }

  g_status.pps_voltage_mv = voltage_mv;  // 中文说明：当前请求的PPS电压（毫伏）
  g_pps_request_ms = HAL_GetTick();
  g_pps_stability_pending = 1U;
  PowerMgr_ResetPpsStabilitySamples();
  return 1U;
}

/*
 * PowerMgr_ResetNegotiation
 * ------------------------------------------------------------
 * 复位 PPS 协商状态机。
 *
 * 这个函数会清空当前协商相关的中间量：
 *   - 初始电压；
 *   - 目标 PPS 电压；
 *   - 过冲/稳定跟踪标志；
 *   - 上次斜率判定时间。
 *
 * 这在输出被禁止、状态切换、错误恢复或重新开始协商时非常重要，
 * 因为若不重置，旧协商状态可能继续影响新的充电过程。
 */
static void PowerMgr_ResetNegotiation(void)
{
  g_negotiation_started = 0U;  // 中文说明：PPS协商是否已经开始
  g_initial_voltage_mv = 0U;  // 中文说明：PPS协商开始时的电压（毫伏）
  g_status.pps_voltage_mv = 0U;  // 中文说明：当前请求的PPS电压（毫伏）
  g_pps_stability_pending = 0U;
  PowerMgr_ResetPpsStabilitySamples();
  g_last_ramp_sample_ms = 0U;  // 中文说明：上次参与PPS爬坡判断的测量时刻（毫秒）
  g_low_voltage_control_sample_ms = 0U;
  g_negative_current_tracking = 0U;  // 中文说明：负电流持续状态是否正在跟踪
}

static uint8_t PowerMgr_HandlePpsStabilityFailure(void)
{
  PowerMgr_SetChargeOutput(0U);
  if (g_pps_stability_retry_count < POWER_MGR_PPS_STABILITY_RETRY_COUNT)
  {
    g_pps_stability_retry_count++;
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
    return 1U;
  }

  g_pps_stability_failed = 1U;
  PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
  TftUi_NotifyMessage("PPS电压未稳定，充电已停止", 3000U);
  return 1U;
}

static uint8_t PowerMgr_HandlePpsStabilityTimeout(uint32_t now)
{
  if ((uint32_t)(now - g_pps_request_ms) <
      POWER_MGR_PPS_STABILITY_TIMEOUT_MS)
  {
    return 0U;
  }

  return PowerMgr_HandlePpsStabilityFailure();
}

static uint8_t PowerMgr_ControlCurrent(uint32_t now, float capacitor_voltage_v,
                                       float target_voltage_v,
                                       float target_current_a)
{
  uint32_t sample_ms = g_status.measurement_tick_ms;  // 中文说明：最近一次测量时刻（毫秒）
  uint16_t requested_mv = g_status.pps_voltage_mv;  // 中文说明：当前请求的PPS电压（毫伏）
  uint16_t next_mv = requested_mv;  // 中文说明：下一次请求的PPS电压（毫伏）
  uint16_t minimum_safe_mv = PowerMgr_RoundPpsUp(capacitor_voltage_v);
  float current_a = g_status.input_current_a;  // 中文说明：实时电流（安培）
  uint8_t at_target = (capacitor_voltage_v >= target_voltage_v) ? 1U : 0U;

  if (PowerMgr_IsLowVoltageDutyActive(capacitor_voltage_v) != 0U)
  {
    PowerMgr_AdjustLowVoltageDuty(current_a, target_current_a, sample_ms);
    return 1U;
  }

  if ((g_status.measurement_valid == 0U) ||
      ((uint32_t)(now - sample_ms) > POWER_MGR_MEASUREMENT_MAX_AGE_MS) ||
      (sample_ms == g_last_ramp_sample_ms) ||
      ((uint32_t)(now - g_last_ramp_ms) <
       POWER_MGR_PPS_RAMP_PERIOD_MS))
  {
    return 1U;
  }
  g_last_ramp_sample_ms = sample_ms;  // 中文说明：上次参与PPS爬坡判断的测量时刻（毫秒）
  g_last_ramp_ms = now;  // 中文说明：上次PPS电压爬坡时刻（毫秒）

  if (current_a > target_current_a + POWER_MGR_CURRENT_DEADBAND_A)
  {
    if (requested_mv > minimum_safe_mv)
    {
      next_mv = (uint16_t)(requested_mv - POWER_MGR_PPS_STEP_MV);
      if (next_mv < minimum_safe_mv)
      {
        next_mv = minimum_safe_mv;  // 中文说明：下一次准备请求的PPS电压（毫伏）
      }
    }
  }
  else if (at_target != 0U)
  {
    return 1U;
  }
  else if ((at_target == 0U) &&
           (current_a < target_current_a - POWER_MGR_CURRENT_DEADBAND_A))
  {
    uint16_t current_ramp_max_mv = POWER_MGR_PPS_MAX_MV;  // 中文说明：PPS爬坡允许的最高电压（毫伏）
    if (requested_mv < current_ramp_max_mv)
    {
      next_mv = (uint16_t)(requested_mv + POWER_MGR_PPS_STEP_MV);
      if (next_mv > current_ramp_max_mv)
      {
        next_mv = current_ramp_max_mv;  // 中文说明：下一次准备请求的PPS电压（毫伏）
      }
    }
  }

  if (next_mv == requested_mv)
  {
    return 1U;
  }

  if (PowerMgr_RequestPps(next_mv) != 0U)
  {
    return 1U;
  }

  PowerMgr_SetChargeOutput(0U);
  PowerMgr_ResetNegotiation();
  PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
  return 0U;
}

/*
 * PowerMgr_Init
 * ------------------------------------------------------------
 * 初始化电源管理模块的全局状态和硬件接口。
 *
 * 关键动作：
 *   - 把 g_status 清零并设置 WAIT_SOURCE 状态；
 *   - 初始化时间戳，确保下一次采样和探测能按计划发生；
 *   - 关闭 CH_EN 输出，保证启动时不意外给负载通电；
 *   - 初始化 CH224A 模块。
 *
 * 这是系统在上电后的第一层安全保护：所有充电逻辑都不会在未
 * 确认输入状态前开始工作。
 */
void PowerMgr_Init(void)
{
  uint32_t now = HAL_GetTick();
  g_status = (PowerMgr_Status_t){0};
  g_status.charge_state = POWER_MGR_CHARGE_WAIT_SOURCE;  // 中文说明：当前充电状态机阶段
  g_last_sample_ms = now;  // 中文说明：上次INA226采样时刻（毫秒）
  g_last_detect_ms = now;  // 中文说明：上次CH224A探测时刻（毫秒）
  g_last_ina_retry_ms = now - POWER_MGR_DEVICE_RETRY_PERIOD_MS;  // 中文说明：上次INA226重试初始化时刻（毫秒）
  g_negative_since_ms = 0U;  // 中文说明：负电流连续出现的起始时刻（毫秒）
  g_last_current_sample_ms = 0U;  // 中文说明：上次有效电流采样时刻（毫秒）
  g_last_ramp_sample_ms = 0U;  // 中文说明：上次参与PPS爬坡判断的测量时刻（毫秒）
  g_pps_request_ms = 0U;  // 中文说明：最近一次PPS电压请求时刻（毫秒）
  PowerMgr_ResetPpsStabilitySamples();
  g_pps_stability_pending = 0U;
  g_pps_stability_retry_count = 0U;
  g_pps_stability_failed = 0U;
  g_last_ramp_ms = 0U;  // 中文说明：上次PPS电压爬坡时刻（毫秒）
  g_source_connected_since_ms = 0U;  // 中文说明：外部电源接通起始时刻（毫秒）
  g_initial_voltage_mv = 0U;  // 中文说明：PPS协商开始时的电压（毫伏）
  g_charge_output_enabled = 0U;  // 中文说明：充电输出是否已使能
  g_weld_inhibit = 0U;  // 中文说明：焊接时是否禁止充电
  g_calibration_inhibit = 0U;  // 中文说明：校准期间是否禁止普通充电
  g_calibration_charge_active = 0U;  // 中文说明：容量校准充电是否正在进行
  g_negotiation_started = 0U;  // 中文说明：PPS协商是否已经开始
  g_negative_current_tracking = 0U;  // 中文说明：负电流持续状态是否正在跟踪
  g_cell_overvoltage_latched = 0U;  // 中文说明：单体过压保护是否已锁存
  g_cell_overvoltage_recovery_tracking = 0U;  // 中文说明：单体过压恢复状态是否正在跟踪
  g_cell_overvoltage_recovery_since_ms = 0U;  // 中文说明：单体过压恢复计时起点（毫秒）
  g_pps_warning_shown = 0U;  // 中文说明：PPS协议电源警告是否已显示
  g_capability_source_state = 0U;  // 中文说明：已解析能力的电源协议状态
  g_low_voltage_duty_percent = POWER_MGR_LOW_VOLTAGE_DUTY_PERCENT;
  g_low_voltage_duty_active = 0U;
  g_low_voltage_control_sample_valid = 0U;
  g_pps_capability_count = 0U;  // 中文说明：有效PPS能力档位数量
  g_calibration_target_voltage_v = 0.0f;  // 中文说明：校准充电目标电压（伏特）
  g_calibration_current_a = 0.0f;  // 中文说明：校准充电目标电流（安培）

  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0U);
  if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  CH224A_Init();
  g_status.ina226_connected = 0U;  // 中文说明：INA226电流采样芯片是否连接
}

static void PowerMgr_ParseSourceCapabilities(void)
{
  uint8_t protocol_status = ch224a_dev.protocol_status;  // 中文说明：协议状态标志
  uint8_t source_state = 0U;  // 中文说明：电源协议状态
  uint8_t data[CH224A_POWER_DATA_SIZE] = {0U};  // 中文说明：数据缓冲区
  uint16_t header = 0U;  // 中文说明：数据包头部
  uint16_t extended_header = 0U;  // 中文说明：扩展数据包头部
  uint16_t data_size = 0U;  // 中文说明：数据长度
  uint8_t pdo_count = 0U;  // 中文说明：电源数据对象数量
  uint8_t pdo_offset = 0U;  // 中文说明：数据对象起始偏移
  uint8_t i = 0U;  // 中文说明：循环计数器
  uint8_t is_extended = 0U;  // 中文说明：是否为扩展数据格式

  if ((protocol_status & 0x10U) != 0U)
  {
    source_state = 2U;  // 中文说明：电源协议状态
  }
  else if ((protocol_status & 0x08U) != 0U)
  {
    source_state = 1U;  // 中文说明：电源协议状态
  }

  if (source_state == 0U)
  {
    g_capability_source_state = 0U;  // 中文说明：已解析能力的电源协议状态
    g_pps_capability_count = 0U;  // 中文说明：有效PPS能力档位数量
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }
  if (g_capability_source_state == source_state)
  {
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }
  g_pps_capability_count = 0U;  // 中文说明：有效PPS能力档位数量
  if (CH224A_ReadPowerData(data) != HAL_OK)
  {
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  header = (uint16_t)data[0] | ((uint16_t)data[1] << 8U);
  is_extended = (uint8_t)((header & 0x8000U) != 0U);
  if ((header == 0U) ||
      ((header & 0x1FU) != (is_extended != 0U ? 0x11U : 0x01U)) ||
      (is_extended != (uint8_t)(source_state == 2U)))
  {
    g_capability_source_state = source_state;  // 中文说明：已解析能力的电源协议状态
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if (is_extended != 0U)
  {
    extended_header = (uint16_t)data[2] | ((uint16_t)data[3] << 8U);
    data_size = extended_header & 0x01FFU;  // 中文说明：协议数据有效长度
    if (((data_size % 4U) != 0U) ||
        (data_size > (CH224A_POWER_DATA_SIZE - 4U)))
    {
      g_capability_source_state = source_state;  // 中文说明：已解析能力的电源协议状态
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
    pdo_count = (uint8_t)(data_size / 4U);
    pdo_offset = 4U;  // 中文说明：电源数据对象起始偏移量
  }
  else
  {
    pdo_count = (uint8_t)((header >> 12U) & 0x07U);
    pdo_offset = 2U;  // 中文说明：电源数据对象起始偏移量
  }

  for (i = 0U; i < pdo_count; i++)
  {
    uint8_t offset = (uint8_t)(pdo_offset + (i * 4U));
    uint32_t pdo = (uint32_t)data[offset] |
                   ((uint32_t)data[offset + 1U] << 8U) |
                   ((uint32_t)data[offset + 2U] << 16U) |
                   ((uint32_t)data[offset + 3U] << 24U);
    if ((uint8_t)(pdo >> 30U) == 3U)
    {
      uint8_t apdo_type = (uint8_t)((pdo >> 28U) & 0x03U);
      if (apdo_type == 0U)
      {
        if (g_pps_capability_count < POWER_MGR_MAX_PPS_APDOS)
        {
          uint16_t min_voltage_mv =
              (uint16_t)(((pdo >> 8U) & 0x00FFU) * 100U);
          uint16_t max_voltage_mv =
              (uint16_t)(((pdo >> 17U) & 0x00FFU) * 100U);
          uint16_t current_ma = (uint16_t)((pdo & 0x007FU) * 50U);
          g_pps_capabilities[g_pps_capability_count].min_voltage_mv =
              min_voltage_mv;  // 中文说明：PPS能力档位最低电压（毫伏）
          g_pps_capabilities[g_pps_capability_count].max_voltage_mv =
              max_voltage_mv;  // 中文说明：PPS能力档位最高电压（毫伏）
          g_pps_capabilities[g_pps_capability_count].max_current_ma =
              current_ma;  // 中文说明：电流值（毫安）
          g_pps_capability_count++;
        }
      }
    }
  }
  if ((g_pps_capability_count == 0U) &&
      (g_pps_warning_shown == 0U))
  {
    TftUi_NotifyMessage("请更换PPS协议电源", 3000U);
    g_pps_warning_shown = 1U;  // 中文说明：PPS协议电源警告是否已显示
  }
  g_capability_source_state = source_state;  // 中文说明：已解析能力的电源协议状态
}

/*
 * PowerMgr_Task
 * ------------------------------------------------------------
 * 周期性扫描外部输入源和 INA226 设备状态。
 *
 * 它的职责包括：
 *   - 以一定周期探测 CH224A 是否存在；
 *   - 从 PD Source Capabilities 中读取 PPS 电流能力；
 *   - 以间隔方式初始化或重试 INA226；
 *   - 若成功读取电压/电流/功率，则更新 g_status.measurement_valid。
 *   - PD/EPR 握手成功后解析 PPS 电流能力。
 *
 * 这个任务不是控制充电本身，而是给整个电源管理系统提供可靠的
 * 输入状态基础；之后的 ChargeTask 会根据这些状态决定是否开启或
 * 停止充电。
 */
void PowerMgr_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint16_t pps_current_limit_ma = 0U;  // 中文说明：PPS电源最大允许电流（毫安）
  uint32_t detect_period_ms =
      (g_status.ch224a_connected != 0U) ?
      POWER_MGR_DETECT_PERIOD_MS : POWER_MGR_DISCONNECTED_RETRY_MS;  // 中文说明：用于记录或传递POWER MGR DISCONNECTED RETRY MS相关数据的变量

  if ((uint32_t)(now - g_last_detect_ms) >= detect_period_ms)
  {
    uint8_t was_connected = g_status.ch224a_connected;  // 中文说明：运行状态标志位
    g_last_detect_ms = now;  // 中文说明：上次CH224A探测时刻（毫秒）
    (void)CH224A_DetectDevice();
    g_status.ch224a_connected = CH224A_IsConnected();
    if (g_status.ch224a_connected == 0U)
    {
      g_source_connected_since_ms = 0U;  // 中文说明：外部电源接通起始时刻（毫秒）
      g_capability_source_state = 0U;  // 中文说明：已解析能力的电源协议状态
      g_pps_capability_count = 0U;  // 中文说明：有效PPS能力档位数量
      g_pps_warning_shown = 0U;  // 中文说明：PPS协议电源警告是否已显示
    }
    else
    {
      if (was_connected == 0U)
      {
        g_source_connected_since_ms = now;  // 中文说明：外部电源接通起始时刻（毫秒）
      }
      PowerMgr_ParseSourceCapabilities();
    }
  }
  if ((g_status.ch224a_connected != 0U) &&
      (g_pps_capability_count == 0U) &&
      (g_pps_warning_shown == 0U) &&
      ((ch224a_dev.protocol_status & 0x18U) == 0U) &&
      ((uint32_t)(now - g_source_connected_since_ms) >=
       POWER_MGR_PPS_DETECTION_TIMEOUT_MS))
  {
    TftUi_NotifyMessage("请更换PPS协议电源", 3000U);
    g_pps_warning_shown = 1U;  // 中文说明：PPS协议电源警告是否已显示
  }
  g_status.source_current_valid =
      PowerMgr_GetPpsCurrentLimitMa(g_status.pps_voltage_mv,
                                    &pps_current_limit_ma);
  g_status.source_max_current_a =
      (float)pps_current_limit_ma / 1000.0f;

  if ((g_status.ina226_connected == 0U) &&
      ((uint32_t)(now - g_last_ina_retry_ms) >=
       POWER_MGR_DEVICE_RETRY_PERIOD_MS))
  {
    g_last_ina_retry_ms = now;  // 中文说明：上次INA226重试初始化时刻（毫秒）
    INA226_Init();
    g_status.ina226_connected = INA226_IsConnected();
  }

  if ((uint32_t)(now - g_last_sample_ms) < POWER_MGR_SAMPLE_PERIOD_MS)
  {
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }
  g_last_sample_ms = now;  // 中文说明：上次INA226采样时刻（毫秒）
  g_status.measurement_valid = 0U;  // 中文说明：最近一次电压、电流和功率测量是否有效

  if (g_status.ina226_connected != 0U)
  {
    INA226_Measurements_t measurements = {0};  // 中文说明：INA226测量结果
    if (INA226_ReadMeasurements(&measurements) == HAL_OK)
    {
      g_status.input_voltage_v = measurements.bus_voltage_v;  // 中文说明：输入电压（伏特）
      g_status.input_current_a = measurements.current_a;  // 中文说明：输入电流（安培）
      g_status.input_power_w = measurements.power_w;  // 中文说明：输入功率（瓦特）
      g_status.measurement_valid = 1U;  // 中文说明：最近一次电压、电流和功率测量是否有效
      g_status.measurement_tick_ms = now;  // 中文说明：最近一次有效测量时刻（毫秒）
    }
    else
    {
      g_status.ina226_connected = 0U;  // 中文说明：INA226电流采样芯片是否连接
    }
  }

  g_status.status_mask = 0U;  // 中文说明：状态标志位掩码
  if (g_status.ch224a_connected != 0U)
  {
    g_status.status_mask |= POWER_MGR_STATUS_CH224A_PRESENT;  // 中文说明：用于记录或传递POWER MGR STATUS CH224A PRESENT相关数据的变量
  }
  if (g_status.ina226_connected != 0U)
  {
    g_status.status_mask |= POWER_MGR_STATUS_INA226_PRESENT;  // 中文说明：用于记录或传递POWER MGR STATUS INA226 PRESENT相关数据的变量
  }
  if (g_status.measurement_valid != 0U)
  {
    g_status.status_mask |= POWER_MGR_STATUS_INPUT_VALID;  // 中文说明：用于记录或传递POWER MGR STATUS INPUT VALID相关数据的变量
  }

}

/*
 * PowerMgr_ChargeTask
 * ------------------------------------------------------------
 * 真正决定是否允许充电以及充电状态切换的核心任务。
 *
 * 它在每次循环中会：
 *   - 获取当前电容组电压和过压状态；
 *   - 读取设定的目标电压、电流、是否允许充电；
 *   - 检查配置禁用、焊接互锁、过压和校准互锁；
 *   - 如果所有条件满足，则让充电状态进入 WAIT_SOURCE/NEGOTIATING/CC/CV 等状态机流程。
 *
 * 这个函数是整个电源控制安全逻辑的集中枢纽：它不会直接做硬件
 * 操作，而是把判断结果交给 SetChargeOutput() 和状态切换逻辑，从而
 * 降低逻辑分散和避免安全策略遗漏。
 */
void PowerMgr_ChargeTask(void)
{
  uint32_t now = HAL_GetTick();
  float capacitor_voltage_v = 0.0f;  // 中文说明：电容组实时电压（伏特）
  float target_voltage_v = 0.0f;  // 中文说明：目标电压（伏特）
  float configured_capacitor_limit_v = 0.0f;  // 中文说明：电压数值（伏特）
  float target_current_a = 0.0f;  // 中文说明：目标电流（安培）
  float overvoltage_cell_v = 0.0f;  // 中文说明：电压数值（伏特）
  float overvoltage_limit_v = 0.0f;  // 中文说明：电压数值（伏特）
  uint8_t capacitor_overvoltage = 0U;  // 中文说明：用于记录或传递capacitor overvoltage相关数据的变量
  uint8_t capacitor_voltage_valid =
      PowerMgr_GetCapacitorVoltage(&capacitor_voltage_v);
  uint8_t overvoltage_cell = 0U;  // 中文说明：用于记录或传递overvoltage cell相关数据的变量
  uint8_t recovery_safe = 0U;  // 中文说明：用于记录或传递recovery safe相关数据的变量
  uint8_t cell_index = 0U;  // 中文说明：发生过压的单体序号
  uint8_t cell_overvoltage = Control_GetOvervoltageCell(
      &overvoltage_cell, &overvoltage_cell_v, &overvoltage_limit_v);
  uint8_t calibration_charge_active = g_calibration_charge_active;  // 中文说明：运行状态标志位
  uint8_t charge_requested = 0U;  // 中文说明：用于记录或传递charge requested相关数据的变量
  TftUiSettings_t settings = {0};  // 中文说明：界面参数设置

  TftUi_GetSettings(&settings);
  target_voltage_v = (calibration_charge_active != 0U) ?
                     g_calibration_target_voltage_v :
                     settings.cell_voltage * (float)settings.capacitor_series;
  configured_capacitor_limit_v =
      settings.cell_voltage * (float)settings.capacitor_series;
  capacitor_overvoltage =
      (uint8_t)((capacitor_voltage_valid != 0U) &&
                (configured_capacitor_limit_v > 0.0f) &&
                (capacitor_voltage_v > configured_capacitor_limit_v));
  target_current_a = (calibration_charge_active != 0U) ?
                     g_calibration_current_a : settings.charge_current_a;  // 中文说明：恒流充电目标电流（安培）
  if (g_status.source_current_valid != 0U)
  {
    float source_current_margin =
        ((capacitor_voltage_valid != 0U) &&
         (PowerMgr_IsLowVoltageDutyActive(capacitor_voltage_v) != 0U)) ?
        POWER_MGR_LOW_VOLTAGE_SOURCE_MARGIN :
        POWER_MGR_SOURCE_CURRENT_MARGIN;
    float source_current_limit_a =
        g_status.source_max_current_a * source_current_margin;
    if (target_current_a > source_current_limit_a)
    {
      target_current_a = source_current_limit_a;  // 中文说明：恒流控制目标电流（安培）
    }
  }
  charge_requested =
      (uint8_t)((calibration_charge_active != 0U) ||
                (settings.charge_enable != 0U));

  if ((cell_overvoltage != 0U) || (capacitor_overvoltage != 0U))
  {
    g_cell_overvoltage_latched = 1U;  // 中文说明：单体过压保护是否已锁存
    g_cell_overvoltage_recovery_tracking = 0U;  // 中文说明：单体过压恢复状态是否正在跟踪
  }

  if (g_cell_overvoltage_latched != 0U)
  {
    if ((capacitor_voltage_valid != 0U) &&
        (settings.capacitor_series > 0U) &&
        (settings.capacitor_series <= 4U) &&
        (settings.cell_voltage > POWER_MGR_OVERVOLTAGE_RECOVERY_HYST_V) &&
        (configured_capacitor_limit_v >
         POWER_MGR_OVERVOLTAGE_RECOVERY_HYST_V) &&
        (capacitor_voltage_v <= configured_capacitor_limit_v -
                                POWER_MGR_OVERVOLTAGE_RECOVERY_HYST_V))
    {
      recovery_safe = 1U;  // 中文说明：用于记录或传递recovery safe相关数据的变量
      for (cell_index = 0U; cell_index < settings.capacitor_series;
           cell_index++)
      {
        if (Control_GetCellVoltage(cell_index) >
            settings.cell_voltage - POWER_MGR_OVERVOLTAGE_RECOVERY_HYST_V)
        {
          recovery_safe = 0U;  // 中文说明：用于记录或传递recovery safe相关数据的变量
          break;
        }
      }
    }

    if (recovery_safe != 0U)
    {
      if (g_cell_overvoltage_recovery_tracking == 0U)
      {
        g_cell_overvoltage_recovery_since_ms = now;  // 中文说明：单体过压恢复计时起点（毫秒）
        g_cell_overvoltage_recovery_tracking = 1U;  // 中文说明：单体过压恢复状态是否正在跟踪
      }
      else if ((uint32_t)(now - g_cell_overvoltage_recovery_since_ms) >=
               POWER_MGR_OVERVOLTAGE_RECOVERY_MS)
      {
        g_cell_overvoltage_latched = 0U;  // 中文说明：单体过压保护是否已锁存
        g_cell_overvoltage_recovery_tracking = 0U;  // 中文说明：单体过压恢复状态是否正在跟踪
      }
    }
    else
    {
      g_cell_overvoltage_recovery_tracking = 0U;  // 中文说明：单体过压恢复状态是否正在跟踪
    }
  }

  if (g_cell_overvoltage_latched != 0U)
  {
    if (g_charge_output_enabled != 0U)
    {
      PowerMgr_SetChargeOutput(0U);
    }
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  /*
   * 充电任务的最终判定顺序里，点焊互锁必须排在所有正常充电条件之前。
   * 这是因为焊接脉冲输出期间，电容放电和器件负载会出现极大瞬态，
   * 若继续允许充电，则会造成焊接功率不稳定和输出控制竞争。
   * 因此只要 g_weld_inhibit 被置位，无论其他条件是否允许，都会被
   * 直接切断 CH_EN，并进入 DISABLED 状态，等焊接结束后再恢复。
   */
  if ((cell_overvoltage != 0U) ||
      (charge_requested == 0U) ||
      (target_current_a <= 0.0f) ||
      (g_weld_inhibit != 0U) ||
      !(configured_capacitor_limit_v > 0.0f) ||
      ((g_calibration_inhibit != 0U) &&
       (calibration_charge_active == 0U)))
  {
    g_pps_stability_retry_count = 0U;
    g_pps_stability_failed = 0U;
    PowerMgr_SetChargeOutput(0U);
    PowerMgr_ResetNegotiation();
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_DISABLED);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if (g_pps_stability_failed != 0U)
  {
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if (capacitor_voltage_valid == 0U)
  {
    g_pps_stability_retry_count = 0U;
    PowerMgr_SetChargeOutput(0U);
    PowerMgr_ResetNegotiation();
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if (g_status.charge_state == POWER_MGR_CHARGE_COMPLETE)
  {
    if (capacitor_voltage_v >=
        target_voltage_v - POWER_MGR_COMPLETE_RECHARGE_HYST_V)
    {
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
  }
  if (capacitor_voltage_v >= target_voltage_v)
  {
    PowerMgr_SetChargeOutput(0U);
    PowerMgr_ResetNegotiation();
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_COMPLETE);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if ((g_charge_output_enabled != 0U) &&
      (g_status.source_current_valid == 0U))
  {
    PowerMgr_SetChargeOutput(0U);
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if (g_charge_output_enabled != 0U)
  {
    if ((g_status.measurement_valid == 0U) ||
        ((uint32_t)(now - g_status.measurement_tick_ms) >
         POWER_MGR_MEASUREMENT_MAX_AGE_MS))
    {
      PowerMgr_SetChargeOutput(0U);
      PowerMgr_ResetNegotiation();
      PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }

    PowerMgr_ApplyChargeOutput(1U);

    if (g_status.measurement_tick_ms != g_last_current_sample_ms)
    {
      uint32_t sample_ms = g_status.measurement_tick_ms;  // 中文说明：最近一次测量时刻（毫秒）
      g_last_current_sample_ms = sample_ms;  // 中文说明：上次有效电流采样时刻（毫秒）
      if (g_status.input_current_a >=
          g_status.source_max_current_a *
          POWER_MGR_SOURCE_OVERCURRENT_MARGIN)
      {
        PowerMgr_SetChargeOutput(0U);
        PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
        return;  // 中文说明：用于记录或传递return相关数据的变量
      }
      if (g_status.input_current_a < 0.0f)
      {
        if (g_negative_current_tracking == 0U)
        {
          g_negative_since_ms = sample_ms;  // 中文说明：负电流连续出现的起始时刻（毫秒）
          g_negative_current_tracking = 1U;  // 中文说明：负电流持续状态是否正在跟踪
        }
        else if ((uint32_t)(sample_ms - g_negative_since_ms) >=
                 POWER_MGR_NEGATIVE_CURRENT_MS)
        {
          PowerMgr_SetChargeOutput(0U);
          PowerMgr_ResetNegotiation();
          PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
          return;  // 中文说明：用于记录或传递return相关数据的变量
        }
      }
      else
      {
        g_negative_current_tracking = 0U;  // 中文说明：负电流持续状态是否正在跟踪
      }
    }

    if (g_status.ch224a_connected != 0U)
    {
      if (PowerMgr_ControlCurrent(now, capacitor_voltage_v,
                                  target_voltage_v, target_current_a) == 0U)
      {
        return;  // 中文说明：用于记录或传递return相关数据的变量
      }
    }
    PowerMgr_SetChargeState((capacitor_voltage_v >= target_voltage_v) ?
                            POWER_MGR_CHARGE_CV : POWER_MGR_CHARGE_CC);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if (g_status.ch224a_connected == 0U)
  {
    if (g_pps_stability_pending != 0U)
    {
      (void)PowerMgr_HandlePpsStabilityFailure();
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
    PowerMgr_ResetNegotiation();
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if ((g_status.measurement_valid == 0U) ||
      ((uint32_t)(now - g_status.measurement_tick_ms) >
       POWER_MGR_MEASUREMENT_MAX_AGE_MS))
  {
    if (g_pps_stability_pending != 0U)
    {
      if (PowerMgr_HandlePpsStabilityTimeout(now) != 0U)
      {
        return;  // 中文说明：用于记录或传递return相关数据的变量
      }
      PowerMgr_SetChargeState(POWER_MGR_CHARGE_NEGOTIATING);
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }

    PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if (g_negotiation_started == 0U)
  {
    float initial_voltage_v =
        (capacitor_voltage_v >= target_voltage_v) ?
        target_voltage_v : capacitor_voltage_v;  // 中文说明：电压数值（伏特）
    g_initial_voltage_mv = PowerMgr_RoundPpsUp(initial_voltage_v);
    if (PowerMgr_RequestPps(g_initial_voltage_mv) == 0U)
    {
      PowerMgr_SetChargeState(POWER_MGR_CHARGE_WAIT_SOURCE);
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
    g_negotiation_started = 1U;  // 中文说明：PPS协商是否已经开始
  }

  if (((uint32_t)(g_status.measurement_tick_ms - g_pps_request_ms) == 0U) ||
      ((uint32_t)(g_status.measurement_tick_ms - g_pps_request_ms) >=
       0x80000000UL))
  {
    if (PowerMgr_HandlePpsStabilityTimeout(now) != 0U)
    {
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_NEGOTIATING);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if (g_status.measurement_tick_ms == g_pps_settle_sample_ms)
  {
    if (PowerMgr_HandlePpsStabilityTimeout(now) != 0U)
    {
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_NEGOTIATING);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }
  g_pps_settle_sample_ms = g_status.measurement_tick_ms;  // 中文说明：PPS稳定判断的最近采样时刻（毫秒）

  g_pps_settle_voltage_samples[g_pps_settle_voltage_sample_index] =
      g_status.input_voltage_v;
  g_pps_settle_voltage_sample_index++;
  if (g_pps_settle_voltage_sample_index >=
      POWER_MGR_PPS_STABILITY_SAMPLE_COUNT)
  {
    g_pps_settle_voltage_sample_index = 0U;
  }
  if (g_pps_settle_voltage_sample_count <
      POWER_MGR_PPS_STABILITY_SAMPLE_COUNT)
  {
    g_pps_settle_voltage_sample_count++;
  }

  if (PowerMgr_IsPpsVoltageStable() == 0U)
  {
    if (PowerMgr_HandlePpsStabilityTimeout(now) != 0U)
    {
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_NEGOTIATING);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if (g_status.source_current_valid == 0U)
  {
    PowerMgr_SetChargeState(POWER_MGR_CHARGE_NEGOTIATING);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  g_pps_stability_retry_count = 0U;
  g_pps_stability_failed = 0U;
  g_pps_stability_pending = 0U;
  PowerMgr_SetChargeOutput(1U);
  PowerMgr_SetChargeState((capacitor_voltage_v >= target_voltage_v) ?
                          POWER_MGR_CHARGE_CV : POWER_MGR_CHARGE_CC);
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

/*
 * PowerMgr_GetStatus
 * ------------------------------------------------------------
 * 把当前电源管理状态复制给调用者。
 *
 * 这通常由 UI 或控制逻辑使用，用于读取：
 *   - 输入电压；
 *   - 输入电流；
 *   - 是否探测到 CH224A/INA226；
 *   - 当前处于哪一个充电状态；
 *   - 当前是否有有效的电源测量。
 *
 * 通过此接口，上层不需要直接访问静态全局变量，能更稳妥地读取状态。
 */
void PowerMgr_GetStatus(PowerMgr_Status_t *status)
{
  if (status != NULL)
  {
    *status = g_status;  // 中文说明：状态信息或状态提示文本
  }
}

/*
 * PowerMgr_StartCalibrationCharge
 * ------------------------------------------------------------
 * 启动校准期间的专用充电任务。
 *
 * 该功能用于要求系统在一个受控的目标电压和目标电流下进行充电，
 * 通常配合容量校准和压降校准使用。它会记录：
 *   - 目标电压；
 *   - 目标电流；
 *   - 当前是否处于校准模式；
 * 同时将系统的充电状态切到需要协商的路径，以供校准任务使用。
 */
uint8_t PowerMgr_StartCalibrationCharge(float target_voltage_v, float current_a)
{
  TftUiSettings_t settings = {0};  // 中文说明：界面参数设置
  float configured_capacitor_limit_v = 0.0f;  // 中文说明：电压数值（伏特）

  TftUi_GetSettings(&settings);
  configured_capacitor_limit_v =
      settings.cell_voltage * (float)settings.capacitor_series;
  if (!(target_voltage_v > 0.0f) ||
      !(configured_capacitor_limit_v > 0.0f) ||
      (target_voltage_v > configured_capacitor_limit_v) ||
      !(current_a > 0.0f) || !(current_a <= 8.0f) ||
      (g_calibration_inhibit == 0U) ||
      (g_weld_inhibit != 0U) ||
      (CH224A_IsConnected() == 0U))
  {
    return 0U;
  }

  PowerMgr_SetChargeOutput(0U);
  g_calibration_target_voltage_v = target_voltage_v;  // 中文说明：校准充电目标电压（伏特）
  g_calibration_current_a = current_a;  // 中文说明：校准充电目标电流（安培）
  g_calibration_charge_active = 1U;  // 中文说明：容量校准充电是否正在进行
  PowerMgr_ResetNegotiation();
  return 1U;
}

void PowerMgr_StopCalibrationCharge(void)
{
  g_calibration_charge_active = 0U;  // 中文说明：容量校准充电是否正在进行
  g_calibration_target_voltage_v = 0.0f;  // 中文说明：校准充电目标电压（伏特）
  g_calibration_current_a = 0.0f;  // 中文说明：校准充电目标电流（安培）
  PowerMgr_SetChargeOutput(0U);
  PowerMgr_ResetNegotiation();
}

/*
 * PowerMgr_SetCalibrationMode
 * ------------------------------------------------------------
 * 设置是否启用校准模式的全局开关。
 *
 * 在校准过程中，系统不能照常接受用户配置的充电允许条件，需让
 * 电源管理模块临时放开或限制某些功能。因此，此函数会在合适时机
 * 打开/关闭 g_calibration_inhibit 等状态，以确保校准期间不会被
 * 其他保护逻辑误判。
 */
void PowerMgr_SetCalibrationMode(uint8_t active)
{
  g_calibration_inhibit = (active != 0U) ? 1U : 0U;
  if (g_calibration_inhibit != 0U)
  {
    PowerMgr_StopCalibrationCharge();
  }
}

/*
 * PowerMgr_SetWeldInhibit
 * ------------------------------------------------------------
 * 设置点焊互锁状态。
 *
 * 当系统正在进行焊接或电容发生异常状态时，必须禁止继续充电，
 * 否则可能导致焊接过程和充电状态互相干扰。这个函数就是上层逻辑
 * 对“充电应被暂时锁定”这一条件的统一表达。
 */
void PowerMgr_SetWeldInhibit(uint8_t active)
{
  g_weld_inhibit = (active != 0U) ? 1U : 0U;
  if (g_weld_inhibit != 0U)
  {
    PowerMgr_SetChargeOutput(0U);
    PowerMgr_ResetNegotiation();
  }
}
