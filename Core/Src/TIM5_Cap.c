#include "TIM5_Cap.h"
#include "tim.h"

#define TIM5_CAP_IC_FILTER              (0x0FU)
#define TIM5_CAP_DEFAULT_ZERO_OFFSET    (187.75f)

volatile uint32_t period_count = 0U;
volatile uint32_t high_level_count = 0U;

static volatile uint8_t tim5_cap_ready = 0U;
static volatile uint32_t tim5_cap_update_count = 0U;
static uint8_t tim5_cap_started = 0U;
static float tim5_cap_zero_offset = TIM5_CAP_DEFAULT_ZERO_OFFSET;

/**
 * @brief 将 PA0 配置为 TIM5_CH1 复用功能输入。
 * @param 无。
 * @details PA0 接收角度传感器的 PWM 信号。TIM5 通道 1 用作复位触发和周期捕获
 *          输入，通道 2 内部映射到同一引脚，用于下降沿高电平捕获。
 * @retval 无。
 */
static void TIM5_Cap_GPIOInit(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();

  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM5;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

/**
 * @brief 将角度归一化到 [0, 360) 范围。
 * @param angle 输入角度，单位为度。
 * @retval 环绕处理后的等效角度，单位为度。
 */
static float TIM5_Cap_NormalizeAngle(float angle)
{
  while (angle >= 360.0f)
  {
    angle -= 360.0f;
  }

  while (angle < 0.0f)
  {
    angle += 360.0f;
  }

  return angle;
}

/**
 * @brief 原子清空捕获的 PWM 数据以及就绪/更新标志。
 * @param 无。
 * @details 短暂关闭中断，避免主循环读取和捕获中断写入造成周期/高电平数据不匹配。
 * @retval 无。
 */
static void TIM5_Cap_ResetData(void)
{
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  period_count = 0U;
  high_level_count = 0U;
  tim5_cap_ready = 0U;
  tim5_cap_update_count = 0U;
  __set_PRIMASK(primask);
}

/**
 * @brief 原子复制最近一次捕获的 PWM 计数值。
 * @param period 最新周期计数输出指针，不能为 NULL。
 * @param high_level 最新高电平计数输出指针，不能为 NULL。
 * @retval 捕获数据已就绪返回 1，否则返回 0。
 */
static uint8_t TIM5_Cap_ReadData(uint32_t *period, uint32_t *high_level)
{
  uint8_t ready;
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  *period = period_count;
  *high_level = high_level_count;
  ready = tim5_cap_ready;
  __set_PRIMASK(primask);

  return ready;
}

/**
 * @brief 配置并启动 PA0 上的 TIM5 PWM 输入捕获。
 * @param 无。
 * @details 将输入捕获通道 1 配置为上升沿捕获，通道 2 配置为下降沿捕获，并配置
 *          TIM5 复位从模式，使每个上升沿都会复位计数器。捕获得到的周期/高电平值
 *          会由 TIM5_Cap_GetAngle() 转换为角度。
 * @retval TIM5 启动成功返回 HAL_OK，否则返回 HAL_ERROR。
 */
HAL_StatusTypeDef TIM5_Cap_Init(void)
{
  TIM_IC_InitTypeDef sConfigIC = {0};
  TIM_SlaveConfigTypeDef sSlaveConfig = {0};

  TIM5_Cap_GPIOInit();

  if (tim5_cap_started != 0U)
  {
    if (TIM5_Cap_Stop() != HAL_OK)
    {
      return HAL_ERROR;
    }
  }

  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = TIM5_CAP_IC_FILTER;
  if (HAL_TIM_IC_ConfigChannel(&htim5, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    return HAL_ERROR;
  }

  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
  sConfigIC.ICSelection = TIM_ICSELECTION_INDIRECTTI;
  if (HAL_TIM_IC_ConfigChannel(&htim5, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    return HAL_ERROR;
  }

  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_RESET;
  sSlaveConfig.InputTrigger = TIM_TS_TI1FP1;
  sSlaveConfig.TriggerPolarity = TIM_TRIGGERPOLARITY_RISING;
  sSlaveConfig.TriggerPrescaler = TIM_TRIGGERPRESCALER_DIV1;
  sSlaveConfig.TriggerFilter = TIM5_CAP_IC_FILTER;
  if (HAL_TIM_SlaveConfigSynchro(&htim5, &sSlaveConfig) != HAL_OK)
  {
    return HAL_ERROR;
  }

  TIM5_Cap_ResetData();

  return TIM5_Cap_Start();
}

/**
 * @brief 启动 TIM5 PWM 输入捕获。
 * @param 无。
 * @details 先以无中断方式启动 CH2 用于高电平捕获，再以中断方式启动 CH1 用于
 *          周期捕获和帧确认。
 * @retval 成功返回 HAL_OK，否则返回失败通道的 HAL 错误状态。
 */
HAL_StatusTypeDef TIM5_Cap_Start(void)
{
  HAL_StatusTypeDef status;

  if (tim5_cap_started != 0U)
  {
    return HAL_OK;
  }

  __HAL_TIM_SET_COUNTER(&htim5, 0U);
  __HAL_TIM_CLEAR_FLAG(&htim5, TIM_FLAG_CC1 | TIM_FLAG_CC2 | TIM_FLAG_UPDATE);

  status = HAL_TIM_IC_Start(&htim5, TIM_CHANNEL_2);
  if (status != HAL_OK)
  {
    return status;
  }

  status = HAL_TIM_IC_Start_IT(&htim5, TIM_CHANNEL_1);
  if (status != HAL_OK)
  {
    (void)HAL_TIM_IC_Stop(&htim5, TIM_CHANNEL_2);
    return status;
  }

  tim5_cap_started = 1U;

  return HAL_OK;
}

/**
 * @brief 停止 TIM5 PWM 输入捕获。
 * @param 无。
 * @details 停止 CH1 中断捕获和 CH2 普通捕获。若捕获已经停止，再次调用会返回
 *          HAL_OK。
 * @retval 两个通道均停止成功返回 HAL_OK，否则返回第一个失败状态。
 */
HAL_StatusTypeDef TIM5_Cap_Stop(void)
{
  HAL_StatusTypeDef status_ch1;
  HAL_StatusTypeDef status_ch2;

  if (tim5_cap_started == 0U)
  {
    return HAL_OK;
  }

  status_ch1 = HAL_TIM_IC_Stop_IT(&htim5, TIM_CHANNEL_1);
  status_ch2 = HAL_TIM_IC_Stop(&htim5, TIM_CHANNEL_2);
  tim5_cap_started = 0U;

  return (status_ch1 == HAL_OK) ? status_ch2 : status_ch1;
}

/**
 * @brief 报告是否已经捕获到有效 PWM 帧。
 * @param 无。
 * @retval 最近一次捕获数据有效返回 1，否则返回 0。
 */
uint8_t TIM5_Cap_IsReady(void)
{
  return tim5_cap_ready;
}

/**
 * @brief 返回最近一次接收的 PWM 周期计数。
 * @param 无。
 * @retval 从一个上升沿到下一个上升沿测得的定时器计数值。
 */
uint32_t TIM5_Cap_GetPeriodCount(void)
{
  return period_count;
}

/**
 * @brief 返回最近一次接收的 PWM 高电平计数。
 * @param 无。
 * @retval 从上升沿到下降沿测得的定时器计数值。
 */
uint32_t TIM5_Cap_GetHighLevelCount(void)
{
  return high_level_count;
}

/**
 * @brief 返回已接收捕获更新次数。
 * @param 无。
 * @retval 有效 TIM5 捕获每次递增的单调更新计数器。
 */
uint32_t TIM5_Cap_GetUpdateCount(void)
{
  return tim5_cap_update_count;
}

/**
 * @brief 设置角度转换使用的机械零点偏移。
 * @param zero_offset_deg 偏移量，单位为度；函数会将其归一化到 [0, 360)。
 * @details 最终角度为 normalize(raw_angle - zero_offset)。调整该值，直到摆杆
 *          直立时读数约为 180 度。
 * @retval 无。
 */
void TIM5_Cap_SetZeroOffset(float zero_offset_deg)
{
  tim5_cap_zero_offset = TIM5_Cap_NormalizeAngle(zero_offset_deg);
}

/**
 * @brief 获取角度转换使用的机械零点偏移。
 * @param 无。
 * @retval 当前已归一化的偏移量，单位为度。
 */
float TIM5_Cap_GetZeroOffset(void)
{
  return tim5_cap_zero_offset;
}

/**
 * @brief 将最新 PWM 占空比转换为传感器原始计数。
 * @param 无。
 * @details 角度传感器通过 PWM 高电平时间比例编码位置。本函数在有效性和范围检查后，
 *          返回 high_level / period * TIM5_CAP_RESOLUTION - 1。
 * @retval 范围 0 到 TIM5_CAP_RESOLUTION - 1 的原始值；数据未就绪或无效时返回
 *         TIM5_CAP_INVALID_VALUE。
 */
float TIM5_Cap_GetEncoderValue(void)
{
  uint32_t period;
  uint32_t high_level;
  float encoder_value;

  if (TIM5_Cap_ReadData(&period, &high_level) == 0U)
  {
    return TIM5_CAP_INVALID_VALUE;
  }

  if ((period == 0U) || (high_level > period))
  {
    return TIM5_CAP_INVALID_VALUE;
  }

  encoder_value = ((float)high_level * TIM5_CAP_RESOLUTION / (float)period) - 1.0f;

  if (encoder_value < 0.0f)
  {
    encoder_value = 0.0f;
  }
  else if (encoder_value > (TIM5_CAP_RESOLUTION - 1.0f))
  {
    encoder_value = TIM5_CAP_RESOLUTION - 1.0f;
  }

  return encoder_value;
}

/**
 * @brief 使用一个已捕获 PWM 样本返回当前摆杆角度。
 * @param 无。
 * @retval 角度范围 [0, 360)；捕获无效时返回 TIM5_CAP_INVALID_VALUE。
 */
float TIM5_Cap_GetAngle(void)
{
  return Get_Position(1U);
}

/**
 * @brief 对多个由 PWM 得到的编码器样本求平均并转换为角度。
 * @param times 需要平均的样本数量；传入 0 时按 1 处理。
 * @details 无效样本会被跳过。最终角度会先减去配置的零点偏移，再归一化。
 * @retval 角度范围 [0, 360)；若没有有效样本则返回 TIM5_CAP_INVALID_VALUE。
 */
float Get_Position(uint16_t times)
{
  uint16_t index;
  uint16_t valid_count = 0U;
  float encoder_value;
  float encoder_sum = 0.0f;
  float angle;

  if (times == 0U)
  {
    times = 1U;
  }

  for (index = 0U; index < times; index++)
  {
    encoder_value = TIM5_Cap_GetEncoderValue();
    if (encoder_value >= 0.0f)
    {
      encoder_sum += encoder_value;
      valid_count++;
    }
    __NOP();
  }

  if (valid_count == 0U)
  {
    return TIM5_CAP_INVALID_VALUE;
  }

  angle = (encoder_sum / (float)valid_count) / TIM5_CAP_RESOLUTION * 360.0f;

  return TIM5_Cap_NormalizeAngle(angle - tim5_cap_zero_offset);
}

/**
 * @brief 处理角度传感器的 HAL TIM 输入捕获事件。
 * @param htim HAL 提供的定时器句柄指针；仅处理 TIM5 活动通道 1 事件。
 * @details 读取通道 1 周期捕获值和通道 2 高电平捕获值，校验后保存共享捕获数据，
 *          递增更新计数，并标记传感器数据已就绪。
 * @retval 无。
 */
void TIM5_Cap_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  uint32_t period;
  uint32_t high_level;

  if ((htim->Instance != TIM5) || (htim->Channel != HAL_TIM_ACTIVE_CHANNEL_1))
  {
    return;
  }

  period = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
  high_level = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);

  if ((period == 0U) || (high_level > period))
  {
    return;
  }

  period_count = period;
  high_level_count = high_level;
  tim5_cap_update_count++;
  tim5_cap_ready = 1U;
}

/**
 * @brief 全局 HAL 输入捕获回调分发函数。
 * @param htim HAL 驱动提供的定时器句柄指针。
 * @details 当前工程使用该回调处理 TIM5 角度采集。若后续其他模块也需要输入捕获
 *          中断，应在本函数中继续分发，不要删除 TIM5_Cap_TIM_IC_CaptureCallback()。
 * @retval 无。
 */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  TIM5_Cap_TIM_IC_CaptureCallback(htim);
}
