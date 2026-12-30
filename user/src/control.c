#include "control.h"
#include <stdio.h>
#include <string.h>
#include "buzzer.h"
#include "adc.h"
#include "tim.h"
#include "power_mgr.h"
#include "bq25792.h"

/*
 * control.c
 * ------------------------------------------------------------
 * 控制核心实现：处理电容电压采样、均衡、点焊时序和保护逻辑。
 *
 * 这个文件是整个系统的动作中心，负责把用户设置转换为实际硬件动作。
 * 例如：
 *   - 根据电压水平判断是否触发均衡；
 *   - 根据工艺参数控制点焊脉冲；
 *   - 根据 ADC 和 BQ25792 测量数据做安全熔断；
 *   - 处理触摸和校准流程。
 *
 * 它会在主循环中周期扫描，以保证所有设备状态都在最短时间内反映。
 */

#define CONTROL_SAMPLE_PERIOD_MS       50U // 中文说明：控制模块主采样周期（毫秒）
#define ADC_VREF_CAL_VDDA_MV          3300.0f // 中文说明：内部参考电压校准时的VDDA基准（毫伏）

/* 通过内部参考电压采样估算当前 ADC 的 VDDA。 */
static float Control_GetActualVrefMv(void)
{
  /* STM32F1出厂内部参考电压(VREFINT)校准值存储地址 (1.2V标定, 3.3V VDD下) */
  uint16_t vrefint_cal = *((volatile uint16_t *)0x1FFFF7BAU);
  uint32_t adc_vrefint_raw = 0U;  // 中文说明：内部参考电压通道ADC原始值
  ADC_ChannelConfTypeDef sConfig = {0};  // 中文说明：ADC通道配置结构

  if (vrefint_cal == 0U || vrefint_cal == 0xFFFFU)
  {
    return 3300.0f; /* 若没有出厂校准值，回退到默认3.3V */
  }

  /* 临时配置ADC1通道17为内部参考电压通道进行单次采样 */
  sConfig.Channel = ADC_CHANNEL_17;  // 中文说明：用于记录或传递Channel相关数据的变量
  sConfig.Rank = ADC_REGULAR_RANK_1;  // 中文说明：用于记录或传递Rank相关数据的变量
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;  // 中文说明：用于记录或传递SamplingTime相关数据的变量
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    return 3300.0f;
  }

  HAL_ADC_Start(&hadc1);
  if (HAL_ADC_PollForConversion(&hadc1, 10U) == HAL_OK)
  {
    adc_vrefint_raw = HAL_ADC_GetValue(&hadc1);
  }
  HAL_ADC_Stop(&hadc1);

  /* 恢复原本的通道1配置以供DMA循环采样使用 */
  sConfig.Channel = ADC_CHANNEL_1;  // 中文说明：用于记录或传递Channel相关数据的变量
  sConfig.Rank = ADC_REGULAR_RANK_1;  // 中文说明：用于记录或传递Rank相关数据的变量
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;  // 中文说明：用于记录或传递SamplingTime相关数据的变量
  (void)HAL_ADC_ConfigChannel(&hadc1, &sConfig);

  if (adc_vrefint_raw == 0U)
  {
    return 3300.0f;
  }

  /* 根据VREFINT实时计算当前的实际VDDA(单位: mV) */
  {
    float actual_vdda_mv = (ADC_VREF_CAL_VDDA_MV * (float)vrefint_cal) / (float)adc_vrefint_raw;
    /* 限制在合理的3.0V ~ 3.6V范围内，防止异常干扰 */
    if (actual_vdda_mv < 3000.0f || actual_vdda_mv > 3600.0f)
    {
      return 3300.0f;
    }
    return actual_vdda_mv;
  }
}

#define ADC_MAX_COUNTS                4095.0f // 中文说明：12位ADC最大计数值
#define ADC_CELL_VOLTAGE_GAIN            1.0f // 中文说明：单体电压ADC增益校准系数
#define CONTROL_BALANCE_SETTLE_MS          5U // 中文说明：均衡切换后的稳定等待时间（毫秒）
#define CONTROL_BALANCE_MIN_VOLTAGE_RATIO 0.50f // 中文说明：允许均衡时最低单体电压占满充电压的比例
#define CONTROL_SAFETY_RECOVERY_SAMPLE_COUNT 3U // 中文说明：安全恢复所需连续有效采样次数
#define ADC_AVERAGE_GROUP_COUNT          16U // 中文说明：ADC滑动平均采样组长度
#define ADC_AVERAGE_TIMEOUT_MS           20U // 中文说明：等待ADC采样完成的超时时间（毫秒）

typedef enum
{
  CONTROL_ADC_SAMPLE_PENDING = 0U,
  CONTROL_ADC_SAMPLE_READY = 1U,
  CONTROL_ADC_SAMPLE_FAILED = 2U
} ControlAdcSampleResult_t;  // 中文说明：ADC采样准备结果枚举类型
#define INPUT_CURRENT_FAULT_LIMIT_A     4.0f // 中文说明：输入电流故障保护阈值（安培）
#define WELD_PWM_COMPARE               800U // 中文说明：焊接PWM比较阈值
#define WELD_COOLDOWN_MS               300U // 中文说明：焊接结束后的冷却时间（毫秒）
#define WELD_TRIGGER_RELEASE_DEBOUNCE_MS 100U // 中文说明：焊接触发释放消抖时间（毫秒）
#define WELD_CONTACT_TEST_MS             5U // 中文说明：焊接接触状态检测时间（毫秒）
#define WELD_VOLTAGE_MIN_RATIO         0.78f // 中文说明：允许焊接的最低电压占满充电压比例
#define WELD_REFERENCE_VOLTAGE_RATIO   0.90f // 中文说明：焊接补偿参考电压占满充电压比例
#define WELD_MIN_COMPENSATION           0.75f // 中文说明：焊接能量补偿最小系数
#define WELD_MAX_COMPENSATION           1.50f // 中文说明：焊接能量补偿最大系数
#define CALIBRATION_SAMPLE_MS             100U // 中文说明：容量校准采样周期（毫秒）
#define CALIBRATION_CURRENT_A             1.5f // 中文说明：容量校准目标电流（安培）
#define CALIBRATION_VSTART_RATIO          0.65f // 中文说明：校准起始电压占满充电压比例
#define CALIBRATION_VEND_RATIO            0.83f // 中文说明：校准结束电压占满充电压比例
#define CALIBRATION_VDROP_MIN_RATIO     0.85f // 中文说明：电压跌落判定最低比例
#define CALIBRATION_VDROP_REFERENCE_RATIO 0.90f // 中文说明：电压跌落判定参考比例
#define CALIBRATION_VDROP_MAX_RATIO     0.95f // 中文说明：电压跌落判定最高比例
#define CALIBRATION_DROP_PULSE_COUNT       5U // 中文说明：校准跌落脉冲次数
#define CALIBRATION_DROP_PULSE_MS        500U // 中文说明：校准跌落脉冲持续时间（毫秒）
#define CALIBRATION_DROP_MIN_V          0.005f // 中文说明：有效校准跌落电压最小值（伏特）
#define CALIBRATION_DROP_MAX_V          3.000f // 中文说明：有效校准跌落电压最大值（伏特）

static uint32_t Control_RoundVoltageMillivolts(float voltage_v)
{
  return (uint32_t)(voltage_v * 1000.0f + 0.5f);
}

extern ADC_HandleTypeDef hadc1;  // 中文说明：ADC1句柄
extern TIM_HandleTypeDef htim1;  // 中文说明：定时器1句柄

typedef enum
{
  CONTROL_CALIBRATION_NONE = 0,
  CONTROL_CALIBRATION_CAPACITOR_BLEED,
  CONTROL_CALIBRATION_CAPACITOR_CHARGE,
  CONTROL_CALIBRATION_VDROP_PULSE
} ControlCalibrationPhase_t;  // 中文说明：控制模块校准阶段枚举类型

typedef enum
{
  CONTROL_WELD_IDLE = 0,
  CONTROL_WELD_PULSE_1,
  CONTROL_WELD_INTERVAL,
  CONTROL_WELD_PULSE_2
} ControlWeldPhase_t;  // 中文说明：点焊状态机阶段枚举类型

static GPIO_TypeDef * const g_balance_ports[4] =
{
  C1_GPIO_Port, C2_GPIO_Port, C3_GPIO_Port, C4_GPIO_Port
};
static const uint16_t g_balance_pins[4] =
{
  C1_Pin, C2_Pin, C3_Pin, C4_Pin
};

static uint32_t g_last_control_scan_ms = 0U;  // 中文说明：控制任务上次扫描时刻（毫秒）
static uint32_t g_last_capacity_integral_ms = 0U;  // 中文说明：容量库仑积分上次采样时刻（毫秒）
static uint32_t g_calibration_phase_tick_ms = 0U;  // 中文说明：校准阶段最近更新时间（毫秒）
static uint32_t g_weld_phase_tick_ms = 0U;  // 中文说明：当前点焊阶段起始时刻（毫秒）
static volatile uint32_t g_weld_cooldown_until_ms = 0U;  // 中文说明：点焊冷却结束时刻（毫秒）
static uint32_t g_touch_trigger_ms = 0U;  // 中文说明：触摸触发起始时刻（毫秒）
static uint32_t g_total_weld_count = 0U;  // 中文说明：累计焊接次数
static uint32_t g_session_weld_count = 0U;  // 中文说明：当前上电会话焊接次数
static volatile uint16_t g_adc_dma_buffer[4U] = {0U};  // 中文说明：ADC四路DMA原始缓冲区
static volatile uint16_t g_adc_average[4U] = {0U};  // 中文说明：各路ADC平均采样值
static volatile uint32_t g_adc_average_sum[4U] = {0U};  // 中文说明：各路ADC累加采样和
static volatile uint8_t g_adc_average_group_count = 0U;  // 中文说明：已完成的ADC平均采样组数
static volatile uint8_t g_adc_average_collecting = 0U;  // 中文说明：ADC平均采样是否正在收集
static volatile uint8_t g_adc_average_ready = 0U;  // 中文说明：一组ADC平均采样是否已就绪
static uint32_t g_adc_average_start_ms = 0U;  // 中文说明：ADC平均采样起始时刻（毫秒）
static uint8_t g_adc_balance_settling = 0U;  // 中文说明：均衡关闭后ADC采样的稳定等待状态
static uint32_t g_adc_balance_settle_start_ms = 0U;  // 中文说明：ADC采样稳定等待起始时刻（毫秒）
static float g_cell_voltage[4U] = {0.0f};  // 中文说明：四路单体电容实时电压（伏特）
static float g_current_a = 0.0f;  // 中文说明：BQ25792 IBUS_ADC输入电流（安培）
static float g_capacity_charge_c = 0.0f;  // 中文说明：容量校准积分得到的电荷量（库仹）
static float g_capacity_start_voltage_v = 0.0f;  // 中文说明：容量校准积分起始电压（伏特）
static float g_capacity_start_threshold_v = 0.0f;  // 中文说明：容量校准起始阈值（伏特）
static float g_capacity_end_threshold_v = 0.0f;  // 中文说明：容量校准结束阈值（伏特）
static float g_weld_start_voltage_v = 0.0f;  // 中文说明：开始点焊时的电容组电压（伏特）
static float g_weld_compensation = 1.0f;  // 中文说明：点焊脉冲宽度电压补偿系数
static uint16_t g_weld_pulse1_ms = 0U;  // 中文说明：第一路点焊脉冲宽度（毫秒）
static uint16_t g_weld_pulse2_ms = 0U;  // 中文说明：第二路点焊脉冲宽度（毫秒）
static uint16_t g_weld_interval_ms = 0U;  // 中文说明：两路点焊脉冲间隔（毫秒）
static uint8_t g_fault_latched = 0U;  // 中文说明：安全故障是否锁存
static uint8_t g_safety_recovery_sample_count = 0U;  // 中文说明：安全故障恢复所需连续有效采样次数
static volatile uint8_t g_touch_pending = 0U;  // 中文说明：触摸中断是否等待主任务处理
static volatile uint8_t g_touch_down = 0U;  // 中文说明：触摸按键是否按下
static volatile uint8_t g_touch_armed = 0U;  // 中文说明：触发器是否已释放并允许下一次点焊
static uint8_t g_touch_release_tracking = 0U;  // 中文说明：是否正在确认触发器稳定释放
static uint32_t g_touch_release_since_ms = 0U;  // 中文说明：触发器开始稳定释放的时刻
static uint8_t g_cell_measurements_valid = 0U;  // 中文说明：四路单体电压测量是否有效
static uint8_t g_settings_recheck_pending = 0U;  // 中文说明：设置变更是否待重新检查
static uint8_t g_adc_dma_started = 0U;  // 中文说明：ADC DMA采集是否已启动
static uint8_t g_capacity_integral_started = 0U;  // 中文说明：容量积分是否已越过起始阈值
static uint8_t g_weld_sequence_counted = 0U;  // 中文说明：本次点焊序列是否已计数
static uint8_t g_weld_energy_pending = 0U;  // 中文说明：点焊能量是否等待焊后电压采样
static uint8_t g_calibration_drop_count = 0U;  // 中文说明：压降校准已完成脉冲次数
static float g_total_voltage_v = 0.0f;  // 中文说明：电容组实时总电压（伏特）
static float g_calibration_drop_samples[CALIBRATION_DROP_PULSE_COUNT] = {0.0f};  // 中文说明：压降校准脉冲采样数组
static volatile ControlCalibrationPhase_t g_calibration_phase = CONTROL_CALIBRATION_NONE;  // 中文说明：当前校准状态机阶段
static volatile ControlWeldPhase_t g_weld_phase = CONTROL_WELD_IDLE;  // 中文说明：当前点焊状态机阶段
static TftUiCalibrationData_t g_calibration_data = {0};  // 中文说明：容量和压降校准数据
static TftUiWorkState_t g_calibration_previous_work_state = TFT_UI_STATE_READY;  // 中文说明：进入校准前的界面工作状态

/* 提前声明常规输出任务，供前置的点焊逻辑调用。 */
static void Control_NormalOutputTask(void);

/* 读取并校验当前设置的串联电容数量。 */
static uint8_t Control_GetCellCount(void)
{
  TftUiSettings_t settings = {0};  // 中文说明：界面参数设置
  TftUi_GetSettings(&settings);
  return ((settings.capacitor_series >= 1U) && (settings.capacitor_series <= 4U)) ?
         settings.capacitor_series : 0U;
}

/* 根据单体耐压和串数计算电容组额定电压。 */
static float Control_GetRatedTotalVoltage(void)
{
  TftUiSettings_t settings = {0};  // 中文说明：界面参数设置
  TftUi_GetSettings(&settings);
  return settings.cell_voltage * (float)settings.capacitor_series;
}

/* 关闭所有单体均衡负载输出。 */
static void Control_DisableBalanceOutputs(void)
{
  uint8_t i = 0U;  // 中文说明：循环计数器
  for (i = 0U; i < 4U; i++)
  {
    HAL_GPIO_WritePin(g_balance_ports[i], g_balance_pins[i], GPIO_PIN_RESET);
  }
}

/*
 * Control_PrepareVoltageSampling
 * ------------------------------------------------------------
 * 以非阻塞方式启动或检查一轮 ADC 平均采样。
 *
 * 返回 PENDING 时，调用方必须在后续任务周期再次调用；只有 DMA
 * 回调完成足够数量的样本后才返回 READY。超过限定时间则清理采样
 * 状态并返回 FAILED，防止 ADC/DMA 异常时一直处于等待状态。
 */
static ControlAdcSampleResult_t Control_PrepareVoltageSampling(void)
{
  uint32_t primask = 0U;  // 中文说明：中断屏蔽寄存器原值
  uint32_t now = HAL_GetTick();
  uint8_t i = 0U;  // 中文说明：循环计数器

  /* 关闭均衡输出后不再做长停顿；让 ADC 的 DMA 收集在后台继续进行。 */
  Control_DisableBalanceOutputs();

  primask = __get_PRIMASK();
  __disable_irq();
  if (g_adc_average_ready != 0U)
  {
    g_adc_average_ready = 0U;  // 中文说明：一组ADC平均采样是否已就绪
    __set_PRIMASK(primask);
    return CONTROL_ADC_SAMPLE_READY;
  }

  if (g_adc_average_collecting != 0U)
  {
    if ((uint32_t)(now - g_adc_average_start_ms) >= ADC_AVERAGE_TIMEOUT_MS)
    {
      g_adc_average_collecting = 0U;  // 中文说明：ADC平均采样是否正在收集
      __set_PRIMASK(primask);
      HAL_GPIO_WritePin(ADC_EN_GPIO_Port, ADC_EN_Pin, GPIO_PIN_RESET);
      return CONTROL_ADC_SAMPLE_FAILED;
    }
    __set_PRIMASK(primask);
    return CONTROL_ADC_SAMPLE_PENDING;
  }

  if (g_adc_balance_settling != 0U)
  {
    if ((uint32_t)(now - g_adc_balance_settle_start_ms) <
        CONTROL_BALANCE_SETTLE_MS)
    {
      __set_PRIMASK(primask);
      return CONTROL_ADC_SAMPLE_PENDING;
    }
    g_adc_balance_settling = 0U;  // 中文说明：均衡关闭后ADC采样的稳定等待状态
  }
  else
  {
    g_adc_balance_settling = 1U;  // 中文说明：均衡关闭后ADC采样的稳定等待状态
    g_adc_balance_settle_start_ms = now;  // 中文说明：ADC采样稳定等待起始时刻（毫秒）
    HAL_GPIO_WritePin(ADC_EN_GPIO_Port, ADC_EN_Pin, GPIO_PIN_SET);
    __set_PRIMASK(primask);
    return CONTROL_ADC_SAMPLE_PENDING;
  }

  for (i = 0U; i < 4U; i++)
  {
    g_adc_average_sum[i] = 0U;  // 中文说明：各路ADC累加采样和
  }
  g_adc_average_group_count = 0U;  // 中文说明：已完成的ADC平均采样组数
  g_adc_average_ready = 0U;  // 中文说明：一组ADC平均采样是否已就绪
  g_adc_average_collecting = 1U;  // 中文说明：ADC平均采样是否正在收集
  g_adc_average_start_ms = now;  // 中文说明：ADC平均采样起始时刻（毫秒）
  __set_PRIMASK(primask);

  return CONTROL_ADC_SAMPLE_PENDING;
}

/* 在临界区内复制一组 ADC 平均采样值。 */
static void Control_GetAdcAverageSnapshot(uint16_t samples[4U])
{
  uint32_t primask = __get_PRIMASK();
  uint8_t i = 0U;  // 中文说明：循环计数器

  __disable_irq();
  for (i = 0U; i < 4U; i++)
  {
    samples[i] = g_adc_average[i];  // 中文说明：四路ADC采样值快照
  }
  __set_PRIMASK(primask);
}

/* 停止点焊 PWM 并清除定时器单脉冲模式。 */
static void Control_StopPulseOutput(void)
{
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
  (void)HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
  htim1.Instance->CR1 &= ~TIM_CR1_OPM;  // 中文说明：用于记录或传递TIM CR1 OPM相关数据的变量
}

/* 使用最新 ADC 平均值计算电容组总电压。 */
static float Control_ReadTotalVoltage(void)
{
  uint8_t i = 0U;  // 中文说明：循环计数器
  uint8_t count = Control_GetCellCount();
  uint16_t samples[4U] = {0U};  // 中文说明：ADC采样结果数组
  float total = 0.0f;  // 中文说明：累加得到的总值
  float dynamic_vref_mv = Control_GetActualVrefMv();

  if ((g_adc_dma_started == 0U) || (count == 0U))
  {
    return 0.0f;
  }
  Control_GetAdcAverageSnapshot(samples);
  for (i = 0U; i < count; i++)
  {
    float pin_voltage = ((float)samples[i] * dynamic_vref_mv) / ADC_MAX_COUNTS;
    total += (pin_voltage * ADC_CELL_VOLTAGE_GAIN) / 1000.0f;
  }
  return total;
}

/* 丢弃焊接期间可能采集的旧电压，等待焊后重新采样。 */
static void Control_ResetAdcAverageForWeldEnergy(void)
{
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  g_adc_average_ready = 0U;  // 中文说明：一组ADC平均采样是否已就绪
  g_adc_average_collecting = 0U;  // 中文说明：ADC平均采样是否正在收集
  g_adc_average_group_count = 0U;  // 中文说明：已完成的ADC平均采样组数
  g_adc_balance_settling = 0U;  // 中文说明：均衡关闭后ADC采样的稳定等待状态
  g_cell_measurements_valid = 0U;  // 中文说明：四路单体电压测量是否有效
  __set_PRIMASK(primask);
  HAL_GPIO_WritePin(ADC_EN_GPIO_Port, ADC_EN_Pin, GPIO_PIN_RESET);
}

/* 使用新采集的焊后电压完成能量估算；失败时标记无效并解除充电互锁。 */
static void Control_CompletePendingWeldEnergy(float voltage_after, uint8_t voltage_valid)
{
  float energy_j = -1.0f;  // 中文说明：用于记录或传递energy j相关数据的变量

  if (g_weld_energy_pending == 0U)
  {
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if ((voltage_valid != 0U) && (g_calibration_data.capacitance_f > 0.0f))
  {
    energy_j = 0.0f;  // 中文说明：用于记录或传递energy j相关数据的变量
    if (voltage_after < g_weld_start_voltage_v)
    {
      energy_j = 0.5f * g_calibration_data.capacitance_f *
                 (g_weld_start_voltage_v * g_weld_start_voltage_v -
                  voltage_after * voltage_after);
    }
  }

  TftUi_SetWeldEnergy(energy_j);
  g_weld_energy_pending = 0U;  // 中文说明：点焊能量是否等待焊后电压采样
  PowerMgr_SetWeldInhibit(0U);
}

/* 输出受限时长的测试脉冲并检测定时器是否正常结束。 */
static uint8_t Control_RunTestPulse(void)
{
  uint32_t start_tick = HAL_GetTick();

  Control_StopPulseOutput();
  __HAL_TIM_SET_COUNTER(&htim1, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, WELD_PWM_COMPARE);
  __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
  /* 接触测试使用单脉冲模式，并限制等待时间，防止定时器异常卡住。 */
  htim1.Instance->CR1 |= TIM_CR1_OPM;  // 中文说明：用于记录或传递TIM CR1 OPM相关数据的变量
  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
  {
    Control_StopPulseOutput();
    return 0U;
  }

  while ((htim1.Instance->CR1 & TIM_CR1_CEN) != 0U)
  {
    if ((uint32_t)(HAL_GetTick() - start_tick) > WELD_CONTACT_TEST_MS)
    {
      Control_StopPulseOutput();
      return 0U;
    }
  }
  Control_StopPulseOutput();
  return 1U;
}

/* 将控制模块的工作状态同步到界面。 */
static void Control_SetWorkState(TftUiWorkState_t state)
{
  TftUi_SetWorkState(state);
}

/* 检查输入过流及反向输入电流保护。 */
static uint8_t Control_CurrentSafetyFaultActive(void)
{
  return (uint8_t)((g_current_a > INPUT_CURRENT_FAULT_LIMIT_A) || (g_current_a < -1.0f));
}

/* 检查单体过压及电流越界等安全故障。 */
static uint8_t Control_SafetyFaultActive(void)
{
  TftUiSettings_t settings = {0};  // 中文说明：界面参数设置
  uint8_t i = 0U;  // 中文说明：循环计数器
  uint8_t count = Control_GetCellCount();
  TftUi_GetSettings(&settings);

  for (i = 0U; i < count; i++)
  {
    if (g_cell_voltage[i] > (settings.cell_voltage + 0.5f))
    {
      return 1U;
    }
  }
  return Control_CurrentSafetyFaultActive();
}

/* 统一停止校准相关输出并恢复校准前的工作状态。 */
static void Control_CalibrationFinish(const char *status)
{
  PowerMgr_StopCalibrationCharge();
  PowerMgr_SetCalibrationMode(0U);
  Control_DisableBalanceOutputs();
  Control_StopPulseOutput();
  g_calibration_phase = CONTROL_CALIBRATION_NONE;  // 中文说明：当前校准状态机阶段
  TftUi_SetCalibrationStatus(status);
  TftUi_SetCalibrationActive(0U);
  Control_SetWorkState(g_calibration_previous_work_state);
}

/* 放电到起始电压后充电，并通过库仑积分恢复电容量校准。 */
static void Control_CapacityCalibrationTask(uint32_t now)
{
  uint8_t i = 0U;  // 中文说明：循环计数器
  uint8_t count = Control_GetCellCount();
  uint8_t cell_above_start = 0U;  // 中文说明：是否有单体高于放电起始电压
  float total_voltage = Control_ReadTotalVoltage();
  TftUiSettings_t settings = {0};  // 中文说明：界面参数设置
  PowerMgr_Status_t status = {0};  // 中文说明：状态信息或状态文本

  TftUi_GetSettings(&settings);
  if (g_calibration_phase == CONTROL_CALIBRATION_CAPACITOR_BLEED)
  {
    Control_StopPulseOutput();
    for (i = 0U; i < 4U; i++)
    {
      if ((i < count) &&
          (g_cell_voltage[i] >= settings.cell_voltage * CALIBRATION_VSTART_RATIO))
      {
        HAL_GPIO_WritePin(g_balance_ports[i], g_balance_pins[i], GPIO_PIN_SET);
        cell_above_start = 1U;  // 中文说明：用于记录或传递cell above start相关数据的变量
      }
      else
      {
        HAL_GPIO_WritePin(g_balance_ports[i], g_balance_pins[i], GPIO_PIN_RESET);
      }
    }

    if (cell_above_start != 0U)
    {
      if ((uint32_t)(now - g_calibration_phase_tick_ms) >= 1000U)
      {
        char status_text[64];  // 中文说明：界面状态提示文本
        uint32_t threshold_mv =
            Control_RoundVoltageMillivolts(settings.cell_voltage *
                                           CALIBRATION_VSTART_RATIO);
        g_calibration_phase_tick_ms = now;  // 中文说明：校准阶段最近更新时间（毫秒）
        snprintf(status_text, sizeof(status_text),
                 "均衡放电：单体低于%lu.%03luV",
                 (unsigned long)(threshold_mv / 1000U),
                 (unsigned long)(threshold_mv % 1000U));
        TftUi_SetCalibrationStatus(status_text);
      }
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }

    Control_DisableBalanceOutputs();
    g_capacity_start_threshold_v =
      Control_GetRatedTotalVoltage() * CALIBRATION_VSTART_RATIO;
    g_capacity_end_threshold_v =
      Control_GetRatedTotalVoltage() * CALIBRATION_VEND_RATIO;
    if (PowerMgr_StartCalibrationCharge(g_capacity_end_threshold_v,
                                        CALIBRATION_CURRENT_A) == 0U)
    {
      Control_CalibrationFinish("充电器或BQ25792不可用");
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
    g_calibration_phase = CONTROL_CALIBRATION_CAPACITOR_CHARGE;  // 中文说明：当前校准状态机阶段
    g_capacity_integral_started = 0U;  // 中文说明：容量积分是否已越过起始阈值
    g_capacity_charge_c = 0.0f;  // 中文说明：容量校准积分得到的电荷量（库仹）
    {
      char status_text[64];  // 中文说明：界面状态提示文本
      uint32_t threshold_mv =
          Control_RoundVoltageMillivolts(g_capacity_start_threshold_v);
      snprintf(status_text, sizeof(status_text), "恒流充电，起点%lu.%03luV",
               (unsigned long)(threshold_mv / 1000U),
               (unsigned long)(threshold_mv % 1000U));
      TftUi_SetCalibrationStatus(status_text);
    }
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if (g_calibration_phase != CONTROL_CALIBRATION_CAPACITOR_CHARGE)
  {
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  PowerMgr_GetStatus(&status);
  if ((status.bq25792_connected == 0U) ||
      (status.measurement_valid == 0U) ||
      ((uint32_t)(now - status.measurement_tick_ms) > 500U))
  {
    Control_CalibrationFinish("BQ25792测量失效，校准中止");
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if (g_capacity_integral_started == 0U)
  {
    if (total_voltage >= g_capacity_start_threshold_v)
    {
      g_capacity_integral_started = 1U;  // 中文说明：容量积分是否已越过起始阈值
      g_capacity_charge_c = 0.0f;  // 中文说明：容量校准积分得到的电荷量（库仹）
      g_capacity_start_voltage_v = total_voltage;  // 中文说明：容量校准积分起始电压（伏特）
      g_last_capacity_integral_ms = now;  // 中文说明：容量库仑积分上次采样时刻（毫秒）
      {
        char status_text[64];  // 中文说明：界面状态提示文本
        uint32_t threshold_mv =
            Control_RoundVoltageMillivolts(g_capacity_start_threshold_v);
        snprintf(status_text, sizeof(status_text),
                 "已到%lu.%03luV，开始积分",
                 (unsigned long)(threshold_mv / 1000U),
                 (unsigned long)(threshold_mv % 1000U));
        TftUi_SetCalibrationStatus(status_text);
      }
    }
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if ((status.input_current_a <= 0.0f) ||
      ((uint32_t)(now - status.measurement_tick_ms) > 150U))
  {
    Control_CalibrationFinish("充电电流无效，校准中止");
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  {
    uint32_t elapsed_ms = now - g_last_capacity_integral_ms;  // 中文说明：已过去的时间（毫秒）
    if (elapsed_ms > (CALIBRATION_SAMPLE_MS * 2U))
    {
      Control_CalibrationFinish("积分采样间隔异常，校准中止");
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
    g_capacity_charge_c += status.input_current_a * ((float)elapsed_ms / 1000.0f);
    g_last_capacity_integral_ms = now;  // 中文说明：容量库仑积分上次采样时刻（毫秒）
  }

  if (total_voltage >= g_capacity_end_threshold_v)
  {
    float voltage_delta = total_voltage - g_capacity_start_voltage_v;  // 中文说明：充电过程的电压增量（伏特）
    float measured_capacitance_f = 0.0f;  // 中文说明：测得的电容量（法拉）
    if (!(voltage_delta > 0.0f))
    {
      Control_CalibrationFinish("容量计算异常，校准失败");
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
    measured_capacitance_f = g_capacity_charge_c / voltage_delta;  // 中文说明：库仑积分测得的电容量（法拉）
    if (!(measured_capacitance_f > 0.0f) || !(measured_capacitance_f < 1000000.0f))
    {
      Control_CalibrationFinish("容量计算异常，校准失败");
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }

    TftUi_LoadCalibrationData(&g_calibration_data);
    g_calibration_data.capacitance_f = measured_capacitance_f;  // 中文说明：校准得到的电容量（法拉）
    if (TftUi_SaveCalibrationData(&g_calibration_data) == 0U)
    {
      Control_CalibrationFinish("Flash写入失败");
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
    Control_CalibrationFinish("容量校准完成，已保存");
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if ((uint32_t)(now - g_calibration_phase_tick_ms) >= 1000U)
  {
    uint32_t current_mv = Control_RoundVoltageMillivolts(total_voltage);
    uint32_t target_mv =
        Control_RoundVoltageMillivolts(g_capacity_end_threshold_v);
    g_calibration_phase_tick_ms = now;  // 中文说明：校准阶段最近更新时间（毫秒）
    {
      char status_text[64];  // 中文说明：界面状态提示文本
      snprintf(status_text, sizeof(status_text), "积分：%lu.%03lu/%lu.%03luV",
               (unsigned long)(current_mv / 1000U),
               (unsigned long)(current_mv % 1000U),
               (unsigned long)(target_mv / 1000U),
               (unsigned long)(target_mv % 1000U));
      TftUi_SetCalibrationStatus(status_text);
    }
  }
}

/* 采集多次测试脉冲压降并保存内阻校准基准。 */
static void Control_VoltageDropCalibrationTask(uint32_t now)
{
  float rated_voltage = Control_GetRatedTotalVoltage();
  float current_voltage = Control_ReadTotalVoltage();

  /* 多次接触测试后取中间三次平均，降低单次接触波动对基准的影响。 */
  if (g_calibration_drop_count >= CALIBRATION_DROP_PULSE_COUNT)
  {
    float sorted[CALIBRATION_DROP_PULSE_COUNT] = {0.0f};  // 中文说明：排序后的压降采样数组
    float reference_drop = 0.0f;  // 中文说明：校准参考压降（伏特）
    uint8_t i = 0U;  // 中文说明：循环计数器
    uint8_t j = 0U;  // 中文说明：内层循环计数器

    memcpy(sorted, g_calibration_drop_samples, sizeof(sorted));
    for (i = 0U; i < CALIBRATION_DROP_PULSE_COUNT; i++)
    {
      for (j = (uint8_t)(i + 1U); j < CALIBRATION_DROP_PULSE_COUNT; j++)
      {
        if (sorted[j] < sorted[i])
        {
          float swap = sorted[i];  // 中文说明：排序交换的临时值
          sorted[i] = sorted[j];  // 中文说明：用于记录或传递sorted相关数据的变量
          sorted[j] = swap;  // 中文说明：用于记录或传递sorted相关数据的变量
        }
      }
    }
    reference_drop = (sorted[1U] + sorted[2U] + sorted[3U]) / 3.0f;
    if ((reference_drop < CALIBRATION_DROP_MIN_V) ||
        (reference_drop > CALIBRATION_DROP_MAX_V))
    {
      Control_CalibrationFinish("压降异常，请压紧点焊笔");
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }

    TftUi_LoadCalibrationData(&g_calibration_data);
    g_calibration_data.voltage_drop_v = reference_drop;  // 中文说明：校准得到的焊接压降基准（伏特）
    if (TftUi_SaveCalibrationData(&g_calibration_data) == 0U)
    {
      Control_CalibrationFinish("Flash写入失败");
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
    Control_CalibrationFinish("内阻基准校准完成");
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if ((uint32_t)(now - g_calibration_phase_tick_ms) < CALIBRATION_DROP_PULSE_MS)
  {
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }
  g_calibration_phase_tick_ms = now;  // 中文说明：校准阶段最近更新时间（毫秒）
  if ((current_voltage < rated_voltage * CALIBRATION_VDROP_MIN_RATIO) ||
      (current_voltage > rated_voltage * CALIBRATION_VDROP_MAX_RATIO))
  {
    char status_text[64];  // 中文说明：界面状态提示文本
    uint32_t target_mv =
        Control_RoundVoltageMillivolts(rated_voltage *
                                       CALIBRATION_VDROP_REFERENCE_RATIO);
    snprintf(status_text, sizeof(status_text), "请充至%lu.%03luV基准",
             (unsigned long)(target_mv / 1000U),
             (unsigned long)(target_mv % 1000U));
    Control_CalibrationFinish(status_text);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  {
    float voltage_before = current_voltage;  // 中文说明：点焊脉冲输出前的电压（伏特）
    float voltage_after = 0.0f;  // 中文说明：点焊脉冲输出后的电压（伏特）
    if (Control_RunTestPulse() == 0U)
    {
      Control_CalibrationFinish("测试脉冲输出失败");
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
    voltage_after = Control_ReadTotalVoltage();
    g_calibration_drop_samples[g_calibration_drop_count] = voltage_before - voltage_after;  // 中文说明：压降校准脉冲采样数组
    if (g_calibration_drop_samples[g_calibration_drop_count] < CALIBRATION_DROP_MIN_V)
    {
      TftUi_NotifyMessage("请压紧点焊笔！", 2000U);
      Control_CalibrationFinish("压降无效，请检查点焊笔和测试片");
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
    g_calibration_drop_count++;
    {
      char status_text[40];  // 中文说明：界面状态提示文本
      snprintf(status_text, sizeof(status_text), "标准脉冲：%u/%u",
               (unsigned int)g_calibration_drop_count,
               (unsigned int)CALIBRATION_DROP_PULSE_COUNT);
      TftUi_SetCalibrationStatus(status_text);
    }
  }
}

/*
 * Control_StartPwmBurst
 * ------------------------------------------------------------
 * 启动一次点焊 PWM 脉冲，并把当前状态机转入对应的阶段。
 *
 * 这里属于非阻塞控制的关键点：不在循环中直接 delay，而是记住
 * 阶段开始时刻，再由 Control_WeldTask() 在后续扫描周期中按时间
 * 推进。这样既能保持主循环响应，也能避免在超声波/电容放电等
 * 关键波形之间发生阻塞，确保用户触摸与安全保护都能被及时处理。
 */
static void Control_StartPwmBurst(uint16_t duration_ms, ControlWeldPhase_t phase, uint32_t now)
{
  if (duration_ms == 0U)
  {
    g_weld_phase = phase;  // 中文说明：当前点焊状态机阶段
    g_weld_phase_tick_ms = now;  // 中文说明：当前点焊阶段起始时刻（毫秒）
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }
  __HAL_TIM_SET_COUNTER(&htim1, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, WELD_PWM_COMPARE);
  htim1.Instance->CR1 &= ~TIM_CR1_OPM;  // 中文说明：用于记录或传递TIM CR1 OPM相关数据的变量
  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
  {
    Control_StopPulseOutput();
    g_weld_phase = CONTROL_WELD_IDLE;  // 中文说明：当前点焊状态机阶段
    PowerMgr_SetWeldInhibit(0U);
    Control_NormalOutputTask();
    TftUi_NotifyMessage("点焊输出故障！", 2000U);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }
  g_weld_phase = phase;  // 中文说明：当前点焊状态机阶段
  g_weld_phase_tick_ms = now;  // 中文说明：当前点焊阶段起始时刻（毫秒）
}

/*
 * Control_CompensatePulse
 * ------------------------------------------------------------
 * 根据当前电容组电压和校准参数，对点焊脉冲宽度做实时补偿。
 *
 * 由于电池/电容电压变动会直接影响等效供电能力，所以不能简单使用
 * 设置值。这里将理论脉冲时长乘以电压补偿系数，并把输出限制在
 * 0~99 ms 内，避免在低压或高压状态下出现过大脉冲导致焊接异常。
 */
static uint16_t Control_CompensatePulse(uint16_t pulse_ms)
{
  uint32_t adjusted = (uint32_t)((float)pulse_ms * g_weld_compensation + 0.5f);
  if (adjusted > 99U)
  {
    adjusted = 99U;  // 中文说明：补偿后的脉冲时长（毫秒）
  }
  return (uint16_t)adjusted;
}

/*
 * Control_FinishWeld
 * ------------------------------------------------------------
 * 结束一轮点焊，将输出关闭并更新焊接统计数据。
 *
 * 这一步会清理 PWM，并在容量校准有效时等待焊后新电压样本，
 * 再估算本次焊接释放的电容能量并更新 TFT UI。这样界面
 * 可以展示本次会话累计次数以及本次焊接的能量值，便于用户观察
 * 设备状态和焊接质量是否正常。
 */
static void Control_FinishWeld(uint32_t now)
{
  Control_StopPulseOutput();
  g_weld_phase = CONTROL_WELD_IDLE;  // 中文说明：当前点焊状态机阶段
  g_weld_cooldown_until_ms = now + WELD_COOLDOWN_MS;  // 中文说明：点焊冷却结束时刻（毫秒）

  /*
   * 点焊结束后先保持充电互锁，等待新电压样本完成能量估算再恢复充电。
   */
  if (g_weld_sequence_counted == 0U)
  {
    if (g_calibration_data.capacitance_f > 0.0f)
    {
      g_weld_energy_pending = 1U;  // 中文说明：点焊能量是否等待焊后电压采样
      Control_ResetAdcAverageForWeldEnergy();
    }
    else
    {
      TftUi_SetWeldEnergy(-1.0f);
    }
    g_session_weld_count++;
    g_total_weld_count++;
    TftUi_SetCounters(g_total_weld_count, g_session_weld_count);
    g_weld_sequence_counted = 1U;  // 中文说明：本次点焊序列是否已计数
  }

  if (g_weld_energy_pending == 0U)
  {
    PowerMgr_SetWeldInhibit(0U);
    Control_NormalOutputTask();
  }
}

/*
 * Control_WeldTask
 * ------------------------------------------------------------
 * 点焊状态机主循环：按时间推进 PULSE_1 -> INTERVAL -> PULSE_2。
 *
 * 每个阶段都保留起始时间戳，系统只需在 Control_Task() 中轮询
 * 当前时间与 g_weld_phase_tick_ms 的差值即可决定是否切换状态。
 * 这样可以在不使用阻塞延时的情况下实现复杂的焊接节拍，避免丢失
 * UI 输入、保护检测和其他背景任务调度。
 */
static void Control_WeldTask(uint32_t now)
{
  uint32_t pulse_duration = 0U;  // 中文说明：当前点焊脉冲持续时间（毫秒）

  /* 点焊各脉冲阶段按时间推进，避免在主循环中用延时等待。 */
  switch (g_weld_phase)
  {
    case CONTROL_WELD_PULSE_1:
      pulse_duration = Control_CompensatePulse(g_weld_pulse1_ms);
      if ((pulse_duration == 0U) ||
          ((uint32_t)(now - g_weld_phase_tick_ms) >= pulse_duration))
      {
        Control_StopPulseOutput();
        if (g_weld_pulse2_ms != 0U)
        {
          g_weld_phase = CONTROL_WELD_INTERVAL;  // 中文说明：当前点焊状态机阶段
          g_weld_phase_tick_ms = now;  // 中文说明：当前点焊阶段起始时刻（毫秒）
        }
        else
        {
          Control_FinishWeld(now);
        }
      }
      break;
    case CONTROL_WELD_INTERVAL:
      if ((uint32_t)(now - g_weld_phase_tick_ms) >= g_weld_interval_ms)
      {
        Control_StartPwmBurst(Control_CompensatePulse(g_weld_pulse2_ms),
                              CONTROL_WELD_PULSE_2, now);
      }
      break;
    case CONTROL_WELD_PULSE_2:
      pulse_duration = Control_CompensatePulse(g_weld_pulse2_ms);
      if ((pulse_duration == 0U) ||
          ((uint32_t)(now - g_weld_phase_tick_ms) >= pulse_duration))
      {
        Control_FinishWeld(now);
      }
      break;
    default:
      break;
  }
}

/*
 * Control_BeginWeld
 * ------------------------------------------------------------
 * 在确认触摸事件和电池条件满足要求后，启动一次新的焊接流程。
 *
 * 该函数先判定当前总电压是否达到最低充电阈值，再读取用户设置中
 * 的脉冲参数和补偿校准值，确保输出设置有效。随后通过试脉冲检测
 * 焊笔是否压紧，若检测不到有效压降则拒绝执行，避免误触发和空焊。
 * 最终会设置焊接状态、开启 PWM 并进入非阻塞状态机。
 */
static void Control_BeginWeld(uint32_t now, float total_voltage)
{
  TftUiSettings_t settings = {0};  // 中文说明：界面参数设置
  float rated_voltage = Control_GetRatedTotalVoltage();

  /* 开始输出前检查电压，并在已校准时用测试脉冲确认焊笔接触。 */
  if (total_voltage < rated_voltage * WELD_VOLTAGE_MIN_RATIO)
  {
    TftUi_NotifyMessage("请充电！", 2000U);
    g_touch_pending = 0U;  // 中文说明：触摸中断是否等待主任务处理
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  g_weld_start_voltage_v = total_voltage;  // 中文说明：开始点焊时的电容组电压（伏特）
  TftUi_GetSettings(&settings);
  g_weld_pulse1_ms = settings.pulse1_ms;  // 中文说明：第一路点焊脉冲宽度（毫秒）
  g_weld_pulse2_ms = settings.pulse2_ms;  // 中文说明：第二路点焊脉冲宽度（毫秒）
  g_weld_interval_ms = settings.interval_ms;  // 中文说明：两路点焊脉冲间隔（毫秒）
  if ((g_weld_pulse1_ms == 0U) && (g_weld_pulse2_ms == 0U))
  {
    g_touch_pending = 0U;  // 中文说明：触摸中断是否等待主任务处理
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  /*
   * 点焊控制拥有最高优先级：一旦开始焊接，必须立即关闭充电输出和均衡
   * 负载，防止充电电流与焊接脉冲同时流入同一路器件造成电压跌落和
   * 状态竞争。
   *
   * 这里的互锁不是单纯“建议”，而是强制性安全策略：焊接期间 CH_EN
   * 会被 PowerMgr_SetWeldInhibit() 拦掉，直到焊接结束后再由控制逻辑手动
   * 复位并恢复正常输出状态。
   */
  PowerMgr_SetWeldInhibit(1U);
  Control_DisableBalanceOutputs();
  if (g_calibration_data.voltage_drop_v > 0.0f)
  {
    float voltage_before = total_voltage;  // 中文说明：点焊脉冲输出前的电压（伏特）
    float voltage_after = 0.0f;  // 中文说明：点焊脉冲输出后的电压（伏特）
    float measured_drop = 0.0f;  // 中文说明：用于记录或传递measured drop相关数据的变量
    if (Control_RunTestPulse() == 0U)
    {
      g_touch_pending = 0U;  // 中文说明：触摸中断是否等待主任务处理
      PowerMgr_SetWeldInhibit(0U);
      Control_NormalOutputTask();
      TftUi_NotifyMessage("点焊输出故障！", 2000U);
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
    voltage_after = Control_ReadTotalVoltage();
    measured_drop = voltage_before - voltage_after;  // 中文说明：用于记录或传递measured drop相关数据的变量
    if ((measured_drop < g_calibration_data.voltage_drop_v * 0.50f) ||
        (measured_drop > g_calibration_data.voltage_drop_v * 1.50f))
    {
      g_touch_pending = 0U;  // 中文说明：触摸中断是否等待主任务处理
      PowerMgr_SetWeldInhibit(0U);
      Control_NormalOutputTask();
      TftUi_NotifyMessage("请压紧点焊笔！", 2000U);
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
  }

  {
    float voltage_ratio = (rated_voltage * WELD_REFERENCE_VOLTAGE_RATIO) / total_voltage;
    float compensation = voltage_ratio * voltage_ratio;  // 中文说明：点焊脉冲补偿系数
    if (compensation < WELD_MIN_COMPENSATION)
    {
      compensation = WELD_MIN_COMPENSATION;  // 中文说明：点焊脉冲补偿系数
    }
    if (compensation > WELD_MAX_COMPENSATION)
    {
      compensation = WELD_MAX_COMPENSATION;  // 中文说明：点焊脉冲补偿系数
    }
    g_weld_compensation = compensation;  // 中文说明：点焊脉冲宽度电压补偿系数
  }

  g_touch_armed = 0U;  // 中文说明：触发器是否已释放并允许下一次点焊
  g_touch_release_tracking = 0U;  // 中文说明：是否正在确认触发器稳定释放
  g_touch_pending = 0U;  // 中文说明：触摸中断是否等待主任务处理
  g_weld_sequence_counted = 0U;  // 中文说明：本次点焊序列是否已计数
  Control_SetWorkState(TFT_UI_STATE_WELDING);
  if (g_weld_pulse1_ms != 0U)
  {
    Control_StartPwmBurst(Control_CompensatePulse(g_weld_pulse1_ms),
                          CONTROL_WELD_PULSE_1, now);
  }
  else
  {
    g_weld_phase = CONTROL_WELD_INTERVAL;  // 中文说明：当前点焊状态机阶段
    g_weld_phase_tick_ms = now;  // 中文说明：当前点焊阶段起始时刻（毫秒）
  }
}

/*
 * Control_NormalOutputTask
 * ------------------------------------------------------------
 * 在非校准、非焊接状态下维持正常的充电/均衡控制。
 *
 * 这里会评估各单体电压是否存在压差过大或过高阈值，并决定是否
 * 打开对应均衡 MOSFET；同时根据当前充电状态切换 UI 到 READY、
 * CHARGING 或 BALANCING。它是整个控制器在稳定状态下的“默认动作”，
 * 也是安全状态和焊接状态退出后恢复正常输出时调用的位置。
 */
static void Control_NormalOutputTask(void)
{
  TftUiSettings_t settings = {0};  // 中文说明：界面参数设置
  PowerMgr_Status_t power_status = {0};  // 中文说明：电源管理模块状态快照
  uint8_t i = 0U;  // 中文说明：循环计数器
  uint8_t count = Control_GetCellCount();
  uint8_t balance_delta_exceeded = 0U;  // 中文说明：是否超过单体电压差限值
  uint8_t balance_overvoltage_exceeded = 0U;  // 中文说明：是否存在单体过压
  uint8_t balance_output_enabled = 0U;  // 中文说明：是否存在正在工作的均衡输出
  float min_voltage = 999.0f;  // 中文说明：所有单体中的最低电压（伏特）
  float max_voltage = 0.0f;  // 中文说明：所有单体中的最高电压（伏特）
  float balance_min_voltage = 0.0f;  // 中文说明：允许启动均衡的最低单体电压（伏特）

  TftUi_GetSettings(&settings);
  PowerMgr_GetStatus(&power_status);
  balance_min_voltage = settings.cell_voltage * CONTROL_BALANCE_MIN_VOLTAGE_RATIO;  // 中文说明：允许启动均衡的最低单体电压（伏特）
  Control_StopPulseOutput();
  if (Control_CurrentSafetyFaultActive() != 0U)
  {
    Control_DisableBalanceOutputs();
    Control_SetWorkState(TFT_UI_STATE_READY);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  for (i = 0U; i < count; i++)
  {
    if (g_cell_voltage[i] < min_voltage)
    {
      min_voltage = g_cell_voltage[i];  // 中文说明：所有单体中的最低电压（伏特）
    }
    if (g_cell_voltage[i] > max_voltage)
    {
      max_voltage = g_cell_voltage[i];  // 中文说明：所有单体中的最高电压（伏特）
    }
  }

  balance_delta_exceeded = (uint8_t)((count > 1U) &&
                                     (settings.balance_delta_v > 0.0f) &&
                                     ((max_voltage - min_voltage) > settings.balance_delta_v));
  for (i = 0U; i < count; i++)
  {
    if (g_cell_voltage[i] > settings.cell_voltage)
    {
      balance_overvoltage_exceeded = 1U;  // 中文说明：是否检测到单体过压
      break;
    }
  }

  if ((balance_delta_exceeded != 0U) || (balance_overvoltage_exceeded != 0U))
  {
    float balance_floor = min_voltage + settings.balance_delta_v;  // 中文说明：触发均衡的最低单体电压（伏特）
    for (i = 0U; i < 4U; i++)
    {
      uint8_t balance_cell = (uint8_t)((i < count) &&
                                       (g_cell_voltage[i] >= balance_min_voltage) &&
                                       ((balance_delta_exceeded != 0U &&
                                         (g_cell_voltage[i] > balance_floor)) ||
                                        (g_cell_voltage[i] > settings.cell_voltage)));
      GPIO_PinState pin = ((i < count) && (balance_cell != 0U)) ?
                          GPIO_PIN_SET : GPIO_PIN_RESET;  // 中文说明：用于记录或传递GPIO PIN RESET相关数据的变量
      HAL_GPIO_WritePin(g_balance_ports[i], g_balance_pins[i], pin);
      if (balance_cell != 0U)
      {
        balance_output_enabled = 1U;  // 中文说明：至少一路均衡负载是否正在输出
      }
    }
    if (balance_output_enabled != 0U)
    {
      Control_SetWorkState(TFT_UI_STATE_BALANCING);
    }
    else
    {
      if ((power_status.charge_state == POWER_MGR_CHARGE_CC) ||
          (power_status.charge_state == POWER_MGR_CHARGE_CV) ||
          (power_status.charge_state == POWER_MGR_CHARGE_NEGOTIATING))
      {
        Control_SetWorkState(TFT_UI_STATE_CHARGING);
      }
      else
      {
        Control_SetWorkState(TFT_UI_STATE_READY);
      }
    }
  }
  else
  {
    Control_DisableBalanceOutputs();
    if ((power_status.charge_state == POWER_MGR_CHARGE_CC) ||
        (power_status.charge_state == POWER_MGR_CHARGE_CV) ||
        (power_status.charge_state == POWER_MGR_CHARGE_NEGOTIATING))
    {
      Control_SetWorkState(TFT_UI_STATE_CHARGING);
    }
    else
    {
      Control_SetWorkState(TFT_UI_STATE_READY);
    }
  }
}

/* 更新单体电压和电流，并调度安全、校准及点焊逻辑。 */
static void Control_UpdateMeasurements(uint32_t now)
{
  ControlAdcSampleResult_t sample_result = CONTROL_ADC_SAMPLE_PENDING;  // 中文说明：用于记录或传递sample result相关数据的变量
  uint8_t i = 0U;  // 中文说明：循环计数器
  uint8_t count = Control_GetCellCount();
  TftUiSettings_t settings = {0};  // 中文说明：界面参数设置
  PowerMgr_Status_t power_status = {0};  // 中文说明：电源管理模块状态快照
  float total_voltage = 0.0f;  // 中文说明：电容组总电压（伏特）

  TftUi_GetSettings(&settings);
  if ((g_adc_dma_started == 0U) || (count == 0U))
  {
    Control_CompletePendingWeldEnergy(0.0f, 0U);
    g_cell_measurements_valid = 0U;  // 中文说明：四路单体电压测量是否有效
    Control_DisableBalanceOutputs();
    Control_StopPulseOutput();
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  sample_result = Control_PrepareVoltageSampling();
  if (sample_result == CONTROL_ADC_SAMPLE_PENDING)
  {
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }
  if (sample_result == CONTROL_ADC_SAMPLE_FAILED)
  {
    Control_CompletePendingWeldEnergy(0.0f, 0U);
    HAL_GPIO_WritePin(ADC_EN_GPIO_Port, ADC_EN_Pin, GPIO_PIN_RESET);
    g_cell_measurements_valid = 0U;  // 中文说明：四路单体电压测量是否有效
    Control_DisableBalanceOutputs();
    Control_StopPulseOutput();
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }
  {
    uint16_t samples[4U] = {0U};  // 中文说明：ADC采样结果数组
    float abs_voltage[4U] = {0.0f};  // 中文说明：用于记录或传递abs voltage相关数据的变量
    float dynamic_vref_mv = Control_GetActualVrefMv();
    Control_GetAdcAverageSnapshot(samples);

    /* 1. 计算各采样点对地的绝对电压（利用动态实时VREF修正） */
    for (i = 0U; i < 4U; i++)
    {
      float adc_pin_mv = ((float)samples[i] * dynamic_vref_mv) / ADC_MAX_COUNTS;
      abs_voltage[i] = (adc_pin_mv * ADC_CELL_VOLTAGE_GAIN) / 1000.0f;
    }

    /* 2. 硬件已经通过LM324完成了差分转换，每个引脚直接对应单体电压 */
    g_cell_voltage[0] = abs_voltage[0];  // 中文说明：四路单体电容实时电压（伏特）
    g_cell_voltage[1] = abs_voltage[1];  // 中文说明：四路单体电容实时电压（伏特）
    g_cell_voltage[2] = abs_voltage[2];  // 中文说明：四路单体电容实时电压（伏特）
    g_cell_voltage[3] = abs_voltage[3];  // 中文说明：四路单体电容实时电压（伏特）

    /* 3. 计算总电压（各单体电压相加） */
    for (i = 0U; i < count; i++)
    {
      total_voltage += g_cell_voltage[i];  // 中文说明：四路单体电容实时电压（伏特）
    }
    g_total_voltage_v = total_voltage;  // 中文说明：电容组实时总电压（伏特）
    g_cell_measurements_valid = 1U;  // 中文说明：四路单体电压测量是否有效

    PowerMgr_GetStatus(&power_status);
    if (power_status.measurement_valid != 0U)
    {
      g_current_a = power_status.input_current_a;  // 中文说明：BQ25792 IBUS_ADC输入电流（安培）
    }
    else
    {
      g_current_a = 0.0f;  // 中文说明：BQ25792 IBUS_ADC输入电流无效时清零（安培）
    }
  }

  Control_CompletePendingWeldEnergy(total_voltage, 1U);

  /* 每轮测量后先处理安全故障，再运行校准、焊接触发和均衡逻辑。 */
  if (Control_SafetyFaultActive() != 0U)
  {
    g_safety_recovery_sample_count = 0U;  // 中文说明：安全故障恢复所需连续有效采样次数
    if (g_fault_latched == 0U)
    {
      TftUi_SetSafetyAlert(TFT_UI_SAFETY_ALERT_CONTROL,
                           1U,
                           "安全保护触发：检查单体电压/电流");
    }
    g_fault_latched = 1U;  // 中文说明：安全故障是否锁存
    g_touch_pending = 0U;  // 中文说明：触摸中断是否等待主任务处理
    if (g_calibration_phase != CONTROL_CALIBRATION_NONE)
    {
      Control_CalibrationFinish("安全保护触发，校准已中止");
    }
    if (g_weld_phase != CONTROL_WELD_IDLE)
    {
      Control_StopPulseOutput();
      g_weld_phase = CONTROL_WELD_IDLE;  // 中文说明：当前点焊状态机阶段
      PowerMgr_SetWeldInhibit(0U);
      TftUi_NotifyMessage("安全保护，点焊中止！", 2000U);
    }
    Control_NormalOutputTask();
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }
  if (g_fault_latched != 0U)
  {
    if (g_safety_recovery_sample_count < CONTROL_SAFETY_RECOVERY_SAMPLE_COUNT)
    {
      g_safety_recovery_sample_count++;
    }
    if (g_safety_recovery_sample_count < CONTROL_SAFETY_RECOVERY_SAMPLE_COUNT)
    {
      Control_NormalOutputTask();
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
    g_fault_latched = 0U;  // 中文说明：安全故障是否锁存
    g_safety_recovery_sample_count = 0U;  // 中文说明：安全故障恢复所需连续有效采样次数
    TftUi_SetSafetyAlert(TFT_UI_SAFETY_ALERT_CONTROL, 0U, NULL);
  }

  if ((g_calibration_phase == CONTROL_CALIBRATION_CAPACITOR_BLEED) ||
      (g_calibration_phase == CONTROL_CALIBRATION_CAPACITOR_CHARGE))
  {
    Control_CapacityCalibrationTask(now);
    if (g_calibration_phase != CONTROL_CALIBRATION_NONE)
    {
      Control_SetWorkState((g_calibration_phase == CONTROL_CALIBRATION_CAPACITOR_BLEED) ?
                           TFT_UI_STATE_BALANCING : TFT_UI_STATE_CHARGING);
    }
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }
  if (g_calibration_phase == CONTROL_CALIBRATION_VDROP_PULSE)
  {
    Control_VoltageDropCalibrationTask(now);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if (g_weld_phase != CONTROL_WELD_IDLE)
  {
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if ((g_touch_pending != 0U) &&
      ((uint32_t)(now - g_touch_trigger_ms) >=
       ((uint32_t)TftUi_GetTriggerTime100ms() * 100U)))
  {
    if ((int32_t)(now - g_weld_cooldown_until_ms) >= 0)
    {
      Control_BeginWeld(now, total_voltage);
    }
  }
  if (g_weld_phase == CONTROL_WELD_IDLE)
  {
    Control_NormalOutputTask();
  }
}

/*
 * Control_StartCalibration
 * ------------------------------------------------------------
 * 根据用户选择启动容量校准或压降校准流程。
 *
 * 进入此函数前，系统必须满足以下条件：
 *   - 当前没有其他正在进行的校准；
 *   - 点焊状态为空闲；
 *   - 电池/电容组电压采样有效；
 *   - 配置参数合法并在安全范围内。
 *
 * 对于容量校准，需要确认外部电源和 BQ25792 采样有效；
 * 对于压降校准，则要求先准备稳定 ADC 平均采样，再确认电压处在
 * 正常的基准区间。成功后会切换到 g_calibration_phase 状态机，
 * 并把界面切换到相应的显示状态。
 */
uint8_t Control_StartCalibration(TftUiCalibrationType_t type)
{
  TftUiSettings_t settings = {0};  // 中文说明：界面参数设置
  PowerMgr_Status_t power_status = {0};  // 中文说明：电源管理模块状态快照
  float rated_voltage = 0.0f;  // 中文说明：电容组额定电压（伏特）
  float voltage = 0.0f;  // 中文说明：用于记录或传递voltage相关数据的变量
  uint32_t now = HAL_GetTick();

  if ((type != TFT_UI_CALIBRATION_CAPACITY) &&
      (type != TFT_UI_CALIBRATION_VOLTAGE_DROP))
  {
    return 0U;
  }
  if ((g_calibration_phase != CONTROL_CALIBRATION_NONE) ||
      (g_weld_phase != CONTROL_WELD_IDLE) ||
      (g_cell_measurements_valid == 0U))
  {
    TftUi_SetCalibrationStatus("设备忙或电压采样无效");
    return 0U;
  }
  TftUi_GetSettings(&settings);
  PowerMgr_GetStatus(&power_status);
  if ((settings.capacitor_series == 0U) ||
      (settings.capacitor_series > 4U) ||
      !(settings.cell_voltage >= 1.0f))
  {
    TftUi_SetCalibrationStatus("电容设置无效，无法校准");
    return 0U;
  }

  rated_voltage = settings.cell_voltage * (float)settings.capacitor_series;
  if (type == TFT_UI_CALIBRATION_CAPACITY)
  {
    float calibration_end_voltage = rated_voltage * CALIBRATION_VEND_RATIO;  // 中文说明：用于记录或传递calibration end voltage相关数据的变量
    if ((calibration_end_voltage < 3.3f) ||
        (calibration_end_voltage > 12.0f))
    {
      TftUi_SetCalibrationStatus("校准目标电压超出3.3-12V范围");
      return 0U;
    }
    if ((power_status.ch224a_connected == 0U) ||
        (power_status.bq25792_connected == 0U) ||
        (power_status.measurement_valid == 0U) ||
        ((uint32_t)(now - power_status.measurement_tick_ms) > 500U))
    {
      TftUi_SetCalibrationStatus("请连接电源后重试");
      return 0U;
    }
  }
  else
  {
    /* 开始校准前已要求有有效测量，直接使用最近一次完成的 ADC 平均值。 */
    voltage = g_total_voltage_v;  // 中文说明：用于记录或传递voltage相关数据的变量
    if ((voltage < rated_voltage * CALIBRATION_VDROP_MIN_RATIO) ||
        (voltage > rated_voltage * CALIBRATION_VDROP_MAX_RATIO))
    {
      char status_text[64];  // 中文说明：界面状态提示文本
      uint32_t target_mv =
          Control_RoundVoltageMillivolts(rated_voltage *
                                         CALIBRATION_VDROP_REFERENCE_RATIO);
      snprintf(status_text, sizeof(status_text), "请充至%lu.%03luV基准",
               (unsigned long)(target_mv / 1000U),
               (unsigned long)(target_mv % 1000U));
      TftUi_SetCalibrationStatus(status_text);
      return 0U;
    }
  }

  g_calibration_previous_work_state = TftUi_GetWorkState();
  PowerMgr_SetCalibrationMode(1U);
  Control_DisableBalanceOutputs();
  Control_StopPulseOutput();
  g_touch_pending = 0U;  // 中文说明：触摸中断是否等待主任务处理
  g_calibration_phase_tick_ms = now;  // 中文说明：校准阶段最近更新时间（毫秒）
  g_calibration_drop_count = 0U;  // 中文说明：压降校准已完成脉冲次数
  memset(g_calibration_drop_samples, 0, sizeof(g_calibration_drop_samples));
  g_capacity_integral_started = 0U;  // 中文说明：容量积分是否已越过起始阈值
  g_capacity_charge_c = 0.0f;  // 中文说明：容量校准积分得到的电荷量（库仹）

  if (type == TFT_UI_CALIBRATION_CAPACITY)
  {
    g_calibration_phase = CONTROL_CALIBRATION_CAPACITOR_BLEED;  // 中文说明：当前校准状态机阶段
    {
      char status_text[64];  // 中文说明：界面状态提示文本
      uint32_t threshold_mv =
          Control_RoundVoltageMillivolts(settings.cell_voltage *
                                         CALIBRATION_VSTART_RATIO);
      snprintf(status_text, sizeof(status_text),
               "均衡放电：单体低于%lu.%03luV",
               (unsigned long)(threshold_mv / 1000U),
               (unsigned long)(threshold_mv % 1000U));
      TftUi_SetCalibrationStatus(status_text);
    }
  }
  else
  {
    g_calibration_phase = CONTROL_CALIBRATION_VDROP_PULSE;  // 中文说明：当前校准状态机阶段
    TftUi_SetCalibrationStatus("焊针压紧标准镍片，准备测试");
  }

  TftUi_SetCalibrationActive(1U);
  return 1U;
}

/* 设置提交后立即要求重新采样并复核所有安全条件。 */
void Control_NotifySettingsChanged(void)
{
  g_settings_recheck_pending = 1U;  // 中文说明：设置变更是否待重新检查
  g_safety_recovery_sample_count = 0U;  // 中文说明：安全故障恢复所需连续有效采样次数
  g_cell_measurements_valid = 0U;  // 中文说明：四路单体电压测量是否有效
  g_touch_pending = 0U;  // 中文说明：触摸中断是否等待主任务处理
  Control_DisableBalanceOutputs();
  if (g_weld_phase != CONTROL_WELD_IDLE)
  {
    Control_StopPulseOutput();
    g_weld_phase = CONTROL_WELD_IDLE;  // 中文说明：当前点焊状态机阶段
    PowerMgr_SetWeldInhibit(0U);
  }
}

/* 请求取消当前校准并安全恢复输出状态。 */
void Control_CancelCalibration(void)
{
  if (g_calibration_phase != CONTROL_CALIBRATION_NONE)
  {
    Control_CalibrationFinish("校准已取消");
  }
}

/* 电源故障时立即关闭充电、均衡、点焊和背光输出。 */
void Control_PowerFailShutdown(void)
{
  HAL_GPIO_WritePin(CH_EN_GPIO_Port, CH_EN_Pin, GPIO_PIN_RESET);
  (void)BQ25792_SetChargeEnabled(0U);
  HAL_GPIO_WritePin(ADC_EN_GPIO_Port, ADC_EN_Pin, GPIO_PIN_RESET);
  Control_DisableBalanceOutputs();
  Control_StopPulseOutput();
  g_touch_pending = 0U;  // 中文说明：触摸中断是否等待主任务处理
  g_touch_armed = 0U;  // 中文说明：触发器是否已释放并允许下一次点焊
  g_touch_release_tracking = 0U;  // 中文说明：是否正在确认触发器稳定释放
  PowerMgr_StopCalibrationCharge();
  PowerMgr_SetCalibrationMode(0U);
  g_calibration_phase = CONTROL_CALIBRATION_NONE;  // 中文说明：当前校准状态机阶段
  TftUi_SetCalibrationActive(0U);
  g_weld_phase = CONTROL_WELD_IDLE;  // 中文说明：当前点焊状态机阶段
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 0U);
}

/* 初始化控制状态、ADC DMA 和硬件输出。 */
void Control_Init(void)
{
  uint8_t i = 0U;  // 中文说明：循环计数器
  for (i = 0U; i < 4U; i++)
  {
    g_adc_dma_buffer[i] = 0U;  // 中文说明：ADC四路DMA原始缓冲区
    g_adc_average_sum[i] = 0U;  // 中文说明：各路ADC累加采样和
    g_adc_average[i] = 0U;  // 中文说明：各路ADC平均采样值
  }
  g_last_control_scan_ms = HAL_GetTick();
  g_fault_latched = 0U;  // 中文说明：安全故障是否锁存
  g_safety_recovery_sample_count = 0U;  // 中文说明：安全故障恢复所需连续有效采样次数
  g_touch_pending = 0U;  // 中文说明：触摸中断是否等待主任务处理
  g_touch_down = 0U;  // 中文说明：触摸按键是否按下
  g_touch_armed = 0U;  // 中文说明：触发器是否已释放并允许下一次点焊
  g_touch_release_tracking = 0U;  // 中文说明：是否正在确认触发器稳定释放
  g_touch_release_since_ms = 0U;  // 中文说明：触发器开始稳定释放的时刻
  g_session_weld_count = 0U;  // 中文说明：当前上电会话焊接次数
  g_total_weld_count = TftUi_LoadPersistentCount();
  g_weld_sequence_counted = 1U;  // 中文说明：本次点焊序列是否已计数
  g_weld_energy_pending = 0U;  // 中文说明：点焊能量是否等待焊后电压采样
  g_cell_measurements_valid = 0U;  // 中文说明：四路单体电压测量是否有效
  g_settings_recheck_pending = 0U;  // 中文说明：设置变更是否待重新检查
  g_total_voltage_v = 0.0f;  // 中文说明：电容组实时总电压（伏特）
  g_adc_dma_started = 0U;  // 中文说明：ADC DMA采集是否已启动
  g_adc_average_collecting = 0U;  // 中文说明：ADC平均采样是否正在收集
  g_adc_average_ready = 0U;  // 中文说明：一组ADC平均采样是否已就绪
  g_adc_average_group_count = 0U;  // 中文说明：已完成的ADC平均采样组数
  g_adc_average_start_ms = 0U;  // 中文说明：ADC平均采样起始时刻（毫秒）
  g_adc_balance_settling = 0U;  // 中文说明：均衡关闭后ADC采样的稳定等待状态
  g_adc_balance_settle_start_ms = 0U;  // 中文说明：ADC采样稳定等待起始时刻（毫秒）
  g_calibration_phase = CONTROL_CALIBRATION_NONE;  // 中文说明：当前校准状态机阶段
  g_weld_phase = CONTROL_WELD_IDLE;  // 中文说明：当前点焊状态机阶段
  TftUi_LoadCalibrationData(&g_calibration_data);
  TftUi_SetCounters(g_total_weld_count, g_session_weld_count);

  HAL_GPIO_WritePin(CH_EN_GPIO_Port, CH_EN_Pin, GPIO_PIN_RESET);
  (void)BQ25792_SetChargeEnabled(0U);
  HAL_GPIO_WritePin(ADC_EN_GPIO_Port, ADC_EN_Pin, GPIO_PIN_RESET);
  Control_DisableBalanceOutputs();
  Control_StopPulseOutput();

  if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)(uintptr_t)g_adc_dma_buffer, 4U) == HAL_OK)
  {
    g_adc_dma_started = 1U;  // 中文说明：ADC DMA采集是否已启动
  }
  else
  {
    Error_Handler();
  }
}

/* 在 ADC DMA 完成回调中累计并生成多次采样平均值。 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  uint8_t i = 0U;  // 中文说明：循环计数器

  if ((hadc != &hadc1) || (g_adc_average_collecting == 0U))
  {
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  for (i = 0U; i < 4U; i++)
  {
    g_adc_average_sum[i] += g_adc_dma_buffer[i];  // 中文说明：ADC四路DMA原始缓冲区
  }
  g_adc_average_group_count++;
  if (g_adc_average_group_count >= ADC_AVERAGE_GROUP_COUNT)
  {
    for (i = 0U; i < 4U; i++)
    {
      g_adc_average[i] =
        (uint16_t)((g_adc_average_sum[i] + (ADC_AVERAGE_GROUP_COUNT / 2U)) /
                   ADC_AVERAGE_GROUP_COUNT);
    }
    g_adc_average_collecting = 0U;  // 中文说明：ADC平均采样是否正在收集
    g_adc_average_ready = 1U;  // 中文说明：一组ADC平均采样是否已就绪
    HAL_GPIO_WritePin(ADC_EN_GPIO_Port, ADC_EN_Pin, GPIO_PIN_RESET);
  }
}

/* 判断当前采样、故障和工作阶段是否允许充电。 */
uint8_t Control_IsChargeSafe(void)
{
  return (uint8_t)(g_cell_measurements_valid != 0U &&
                   g_fault_latched == 0U &&
                   Control_SafetyFaultActive() == 0U &&
                   g_calibration_phase == CONTROL_CALIBRATION_NONE &&
                   g_weld_phase == CONTROL_WELD_IDLE);  // 中文说明：当前点焊状态机阶段
}

/* 返回当前正在执行均衡的单体位掩码。 */
uint8_t Control_GetBalanceMask(void)
{
  uint8_t i = 0U;  // 中文说明：循环计数器
  uint8_t count = Control_GetCellCount();
  uint8_t mask = 0U;  // 中文说明：用于记录或传递mask相关数据的变量

  for (i = 0U; i < count; i++)
  {
    if (HAL_GPIO_ReadPin(g_balance_ports[i], g_balance_pins[i]) == GPIO_PIN_SET)
    {
      mask |= (uint8_t)(1U << i);
    }
  }
  return mask;
}

/*
 * Control_Task
 * ------------------------------------------------------------
 * 此函数是控制器主循环中的统一入口，每个系统周期都会执行。
 *
 * 它首先检查点焊状态机是否处于活动阶段；若是，则推进焊接节拍，
 * 否则直接进入采样循环。随后根据采样周期或外部设置变更信号触发
 * 一次新的电压/电流更新；这样既能保证实时响应，也能减少无意义的
 * 重复测量和 CPU 占用。
 */
void Control_Task(void)
{
  uint32_t now = HAL_GetTick();
  if (g_weld_phase != CONTROL_WELD_IDLE)
  {
    Control_WeldTask(now);
  }

  if ((g_settings_recheck_pending != 0U) ||
      (g_adc_balance_settling != 0U) ||
      (g_adc_average_collecting != 0U) ||
      (g_adc_average_ready != 0U) ||
      (g_weld_energy_pending != 0U) ||
      ((uint32_t)(now - g_last_control_scan_ms) >= CONTROL_SAMPLE_PERIOD_MS))
  {
    g_last_control_scan_ms = now;  // 中文说明：控制任务上次扫描时刻（毫秒）
    g_settings_recheck_pending = 0U;  // 中文说明：设置变更是否待重新检查
    Control_UpdateMeasurements(now);
  }
}

/* 获取有效配置范围内指定单体的电压。 */
float Control_GetCellVoltage(uint8_t index)
{
  if ((index >= 4U) || (index >= Control_GetCellCount()))
  {
    return 0.0f;
  }
  return g_cell_voltage[index];
}

/* 获取指定 ADC 单体电压，仅在采样有效时返回数值。 */
float Control_GetAdcCellVoltage(uint8_t index)
{
  if ((index >= 4U) || (g_cell_measurements_valid == 0U))
  {
    return 0.0f;
  }
  return g_cell_voltage[index];
}

/* 获取有效的电容组总电压并通过参数返回。 */
uint8_t Control_GetTotalVoltage(float *total_voltage_v)
{
  if ((total_voltage_v == NULL) || (g_cell_measurements_valid == 0U))
  {
    return 0U;
  }

  *total_voltage_v = g_total_voltage_v;  // 中文说明：电容组实时总电压（伏特）
  return 1U;
}

/* 返回首个超过单体耐压设定值的有效单体测量。 */
uint8_t Control_GetOvervoltageCell(uint8_t *cell_index,
                                   float *cell_voltage_v,
                                   float *limit_voltage_v)
{
  TftUiSettings_t settings = {0};  // 中文说明：界面参数设置
  uint8_t i = 0U;  // 中文说明：循环计数器
  uint8_t count = Control_GetCellCount();

  if ((cell_index == NULL) || (cell_voltage_v == NULL) ||
      (limit_voltage_v == NULL) || (g_cell_measurements_valid == 0U))
  {
    return 0U;
  }

  TftUi_GetSettings(&settings);
  for (i = 0U; i < count; i++)
  {
    if (g_cell_voltage[i] > settings.cell_voltage)
    {
      *cell_index = (uint8_t)(i + 1U);
      *cell_voltage_v = g_cell_voltage[i];  // 中文说明：发生过压的单体电压（伏特）
      *limit_voltage_v = settings.cell_voltage;  // 中文说明：对应单体的过压阈值（伏特）
      return 1U;
    }
  }

  return 0U;
}

/* 返回最近一次更新的BQ25792 IBUS_ADC输入电流值，单位为安培。 */
float Control_GetCurrentA(void)
{
  return g_current_a;
}

/*
 * Control_HandleTouch
 * ------------------------------------------------------------
 * 监听触摸开关的电平变化，并在满足条件时记录焊接触发请求。
 *
 * 由于触摸按键本身没有可靠的边沿电路，代码通过 g_touch_down 记录
 * 当前按下状态，只在从“未按下”转为“按下”时建立一次有效触发事件。
 * 焊接后必须先等触发输入连续释放一段时间，才能重新触发，避免粘针
 * 或触点抖动导致连续点焊。
 */
void Control_HandleTouch(void)
{
  uint32_t now = HAL_GetTick();

  if (HAL_GPIO_ReadPin(Touch_GPIO_Port, Touch_Pin) == GPIO_PIN_RESET)
  {
    g_touch_release_tracking = 0U;  // 中文说明：是否正在确认触发器稳定释放
    if (g_touch_down == 0U)
    {
      g_touch_down = 1U;  // 中文说明：触摸按键是否按下
      if ((g_touch_armed != 0U) &&
          (g_weld_phase == CONTROL_WELD_IDLE) &&
          (g_calibration_phase == CONTROL_CALIBRATION_NONE) &&
          (g_fault_latched == 0U) &&
          ((int32_t)(now - g_weld_cooldown_until_ms) >= 0))
      {
        g_touch_pending = 1U;  // 中文说明：触摸中断是否等待主任务处理
        g_touch_trigger_ms = now;  // 中文说明：触摸触发起始时刻（毫秒）
      }
    }
  }
  else
  {
    g_touch_down = 0U;  // 中文说明：触摸按键是否按下
    if ((g_touch_armed == 0U) &&
        (g_weld_phase == CONTROL_WELD_IDLE) &&
        (g_calibration_phase == CONTROL_CALIBRATION_NONE) &&
        (g_fault_latched == 0U) &&
        ((int32_t)(now - g_weld_cooldown_until_ms) >= 0))
    {
      if (g_touch_release_tracking == 0U)
      {
        g_touch_release_tracking = 1U;  // 中文说明：是否正在确认触发器稳定释放
        g_touch_release_since_ms = now;  // 中文说明：触发器开始稳定释放的时刻
      }
      else if ((uint32_t)(now - g_touch_release_since_ms) >=
               WELD_TRIGGER_RELEASE_DEBOUNCE_MS)
      {
        g_touch_armed = 1U;  // 中文说明：触发器是否已释放并允许下一次点焊
        g_touch_release_tracking = 0U;  // 中文说明：是否正在确认触发器稳定释放
      }
    }
    else
    {
      g_touch_release_tracking = 0U;  // 中文说明：是否正在确认触发器稳定释放
    }
  }
}
