#include "gray.h"

static GPIO_TypeDef * const gray_ports[GRAY_CHANNEL_COUNT] =
{
  Gray1_GPIO_Port,
  Gray2_GPIO_Port,
  Gray3_GPIO_Port,
  Gray4_GPIO_Port,
  Gray5_GPIO_Port,
  Gray6_GPIO_Port,
  Gray7_GPIO_Port,
  Gray8_GPIO_Port
};

static const uint16_t gray_pins[GRAY_CHANNEL_COUNT] =
{
  Gray1_Pin,
  Gray2_Pin,
  Gray3_Pin,
  Gray4_Pin,
  Gray5_Pin,
  Gray6_Pin,
  Gray7_Pin,
  Gray8_Pin
};

static const int gray_weights[GRAY_CHANNEL_COUNT] =
{
  -35, -25, -15, -5, 5, 15, 25, 35
};

/**
 * @brief 配置 8 路灰度传感器输入。
 * @param 无。
 * @details 使能 GPIOE/GPIOF/GPIOG 时钟，并将 Gray1 到 Gray8 配置为数字输入。
 *          输入上下拉模式来自 GRAY_GPIO_PULL；若传感器板已有不同硬件上下拉，
 *          可在 gray.h 中修改。
 * @retval 无。
 */
void Gray_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GRAY_GPIO_PULL;

  GPIO_InitStruct.Pin = Gray1_Pin | Gray3_Pin | Gray4_Pin | Gray5_Pin;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = Gray2_Pin;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = Gray6_Pin | Gray7_Pin | Gray8_Pin;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);
}

/**
 * @brief 读取 8 路灰度传感器有效掩码。
 * @param 无。
 * @details 传感器顺序按从左到右 Gray1 到 Gray8；bit0 表示 Gray1，bit7 表示
 *          Gray8。当 GPIO 电平等于 GRAY_ACTIVE_STATE 时，对应位被置 1。
 * @retval 8 位有效掩码。
 */
uint8_t Gray_Read(void)
{
  uint8_t value = 0U;

  for (uint8_t index = 0U; index < GRAY_CHANNEL_COUNT; index++)
  {
    if (HAL_GPIO_ReadPin(gray_ports[index], gray_pins[index]) == GRAY_ACTIVE_STATE)
    {
      value |= (uint8_t)(1U << index);
    }
  }

  return value;
}

/**
 * @brief 判断传感器阵列是否检测到整片黑色区域。
 * @param 无。
 * @details 只有 Gray_Read() 返回的 8 个 bit 全部有效时才返回真，适合用于检测
 *          A/B 点黑色圆形标记。
 * @retval 8 路通道全部有效返回 1，否则返回 0。
 */
uint8_t Gray_AllBlack(void)
{
  return (Gray_Read() == 0xFFU) ? 1U : 0U;
}

/**
 * @brief 统计有效灰度传感器通道数量。
 * @param 无。
 * @details 相比 Gray_AllBlack() 更宽容，可用于小车斜着经过宽黑色标记时的终点
 *          检测。
 * @retval 有效通道数量，范围 0 到 8。
 */
uint8_t Gray_CountActive(void)
{
  uint8_t value = Gray_Read();
  uint8_t count = 0U;

  for (uint8_t index = 0U; index < GRAY_CHANNEL_COUNT; index++)
  {
    if ((value & (uint8_t)(1U << index)) != 0U)
    {
      count++;
    }
  }

  return count;
}

/**
 * @brief 根据有效传感器位置计算加权巡线误差。
 * @param 无。
 * @details 每个有效传感器按从左到右贡献固定权重：
 *          -35、-25、-15、-5、+5、+15、+25、+35。函数返回有效权重的平均值，
 *          并四舍五入到较近整数。负值表示线在中心左侧，正值表示线在中心右侧。
 *          没有任何传感器有效时返回 0，使调用者保持原有/平衡行为，而不是突然转向。
 * @retval 加权巡线误差。
 */
int Gray_GetError(void)
{
  uint8_t value = Gray_Read();
  int sum = 0;
  int count = 0;

  for (uint8_t index = 0U; index < GRAY_CHANNEL_COUNT; index++)
  {
    if ((value & (uint8_t)(1U << index)) != 0U)
    {
      sum += gray_weights[index];
      count++;
    }
  }

  if (count == 0)
  {
    return 0;
  }

  if (sum >= 0)
  {
    return (sum + (count / 2)) / count;
  }

  return (sum - (count / 2)) / count;
}
