#include "motor.h"
#include "tim.h"

#define MOTOR_LEFT_PWM_CHANNEL    TIM_CHANNEL_1
#define MOTOR_RIGHT_PWM_CHANNEL   TIM_CHANNEL_2

#define MOTOR_LEFT_IN1_PORT       GPIOG
#define MOTOR_LEFT_IN1_PIN        GPIO_PIN_7
#define MOTOR_LEFT_IN2_PORT       GPIOG
#define MOTOR_LEFT_IN2_PIN        GPIO_PIN_8

#define MOTOR_RIGHT_IN1_PORT      GPIOG
#define MOTOR_RIGHT_IN1_PIN       GPIO_PIN_5
#define MOTOR_RIGHT_IN2_PORT      GPIOG
#define MOTOR_RIGHT_IN2_PIN       GPIO_PIN_6

#define MOTOR_LEFT_POLARITY       (-1)
#define MOTOR_RIGHT_POLARITY      (1)

static int16_t motor_left_command = 0;
static int16_t motor_right_command = 0;
static uint16_t motor_deadband = MOTOR_DEFAULT_DEADBAND;

/**
 * @brief 将电机控制量限制在 TB6612 可用 PWM 控制范围内。
 * @param command 限幅前的有符号控制量；按当前极性设置，正值表示前进，
 *        负值表示后退。
 * @retval 限幅后的控制量，范围为 [-MOTOR_CMD_MAX, +MOTOR_CMD_MAX]。
 */
static int16_t Motor_LimitCommand(int32_t command)
{
  if (command > MOTOR_CMD_MAX)
  {
    return MOTOR_CMD_MAX;
  }

  if (command < -MOTOR_CMD_MAX)
  {
    return -MOTOR_CMD_MAX;
  }

  return (int16_t)command;
}

/**
 * @brief 将较小的非零控制量提升到静摩擦补偿范围。
 * @param command 已完成限幅的有符号控制量。
 * @details TB6612 和直流电机在很小 PWM 占空比下可能无法转动。本函数保持
 *          0 输出不变，但会把过小的正/负控制量提升到 +/-motor_deadband，
 *          使车轮更容易起转。
 * @retval 完成死区补偿后的控制量。
 */
static int16_t Motor_ApplyDeadband(int16_t command)
{
  if (command == 0)
  {
    return 0;
  }

  if ((command > 0) && (command < (int16_t)motor_deadband))
  {
    return (int16_t)motor_deadband;
  }

  if ((command < 0) && (command > -(int16_t)motor_deadband))
  {
    return -(int16_t)motor_deadband;
  }

  return command;
}

/**
 * @brief 将有符号电机控制量的幅值写入一路 TIM1 PWM 通道。
 * @param channel TIM1 输出比较通道，通常为 TIM_CHANNEL_1 或 TIM_CHANNEL_2。
 * @param command 电机控制量，单位为千分比；本函数只使用绝对值转换为 PWM
 *        占空比，方向由 Motor_SetDirection() 处理。
 * @retval 无。
 */
static void Motor_SetPwm(uint32_t channel, int16_t command)
{
  uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1);
  uint32_t pulse = ((uint32_t)((command >= 0) ? command : -command) * (period + 1U)) / MOTOR_CMD_MAX;

  if (pulse > period)
  {
    pulse = period;
  }

  __HAL_TIM_SET_COMPARE(&htim1, channel, pulse);
  
}

/**
 * @brief 设置一路电机对应的两个 TB6612 方向输入引脚。
 * @param in1_port TB6612 IN1 所在 GPIO 端口。
 * @param in1_pin TB6612 IN1 对应 GPIO 引脚掩码。
 * @param in2_port TB6612 IN2 所在 GPIO 端口。
 * @param in2_pin TB6612 IN2 对应 GPIO 引脚掩码。
 * @param command 有符号电机控制量；正值设置 IN1=1/IN2=0，负值设置
 *        IN1=0/IN2=1，零值清空两个方向引脚用于停止/滑行。
 * @retval 无。
 */
static void Motor_SetDirection(GPIO_TypeDef *in1_port,
                               uint16_t in1_pin,
                               GPIO_TypeDef *in2_port,
                               uint16_t in2_pin,
                               int16_t command)
{
  if (command > 0)
  {
    HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_RESET);
  }
  else if (command < 0)
  {
    HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_SET);
  }
  else
  {
    HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_RESET);
  }
}

/**
 * @brief 初始化左右两路 TB6612 电机输出。
 * @details 启动左轮 PE9 对应的 TIM1 CH1 和右轮 PE11 对应的 TIM1 CH2，
 *          随后停止两路电机，使驱动输出处于确定状态。
 * @retval HAL_OK 表示两路 PWM 均启动成功，否则返回 HAL_ERROR。
 */
HAL_StatusTypeDef Motor_Init(void)
{
  if (HAL_TIM_PWM_Start(&htim1, MOTOR_LEFT_PWM_CHANNEL) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (HAL_TIM_PWM_Start(&htim1, MOTOR_RIGHT_PWM_CHANNEL) != HAL_OK)
  {
    return HAL_ERROR;
  }

  Motor_Stop();

  return HAL_OK;
}

/**
 * @brief 将左右轮控制量输出到 TB6612。
 * @param left_permille 左轮控制量，单位为千分比，范围 -1000 到 +1000；
 *        极性调对后，正值应使左轮向前。
 * @param right_permille 右轮控制量，单位为千分比，范围 -1000 到 +1000；
 *        极性调对后，正值应使右轮向前。
 * @details 函数会应用 MOTOR_LEFT_POLARITY/MOTOR_RIGHT_POLARITY，完成限幅和
 *          死区补偿，设置 PG7/PG8 与 PG5/PG6 方向引脚，并更新 PE9/PE11 PWM。
 * @retval 无。
 */
void Motor_Set(int16_t left_permille, int16_t right_permille)
{
  int16_t left = Motor_LimitCommand((int32_t)left_permille * MOTOR_LEFT_POLARITY);
  int16_t right = Motor_LimitCommand((int32_t)right_permille * MOTOR_RIGHT_POLARITY);

  left = Motor_ApplyDeadband(left);
  right = Motor_ApplyDeadband(right);

  motor_left_command = left;
  motor_right_command = right;

  Motor_SetDirection(MOTOR_LEFT_IN1_PORT, MOTOR_LEFT_IN1_PIN,
                     MOTOR_LEFT_IN2_PORT, MOTOR_LEFT_IN2_PIN, left);
  Motor_SetDirection(MOTOR_RIGHT_IN1_PORT, MOTOR_RIGHT_IN1_PIN,
                     MOTOR_RIGHT_IN2_PORT, MOTOR_RIGHT_IN2_PIN, right);

  Motor_SetPwm(MOTOR_LEFT_PWM_CHANNEL, left);
  Motor_SetPwm(MOTOR_RIGHT_PWM_CHANNEL, right);
}

/**
 * @brief 立即停止左右车轮电机。
 * @details 清空已保存的控制量，将 TIM1 CH1/CH2 比较值置零，并清空所有
 *          TB6612 方向引脚。
 * @retval 无。
 */
void Motor_Stop(void)
{
  motor_left_command = 0;
  motor_right_command = 0;

  __HAL_TIM_SET_COMPARE(&htim1, MOTOR_LEFT_PWM_CHANNEL, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, MOTOR_RIGHT_PWM_CHANNEL, 0U);

  HAL_GPIO_WritePin(MOTOR_LEFT_IN1_PORT, MOTOR_LEFT_IN1_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_LEFT_IN2_PORT, MOTOR_LEFT_IN2_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_RIGHT_IN1_PORT, MOTOR_RIGHT_IN1_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_RIGHT_IN2_PORT, MOTOR_RIGHT_IN2_PIN, GPIO_PIN_RESET);
}

/**
 * @brief 配置静摩擦死区补偿。
 * @param deadband_permille 最小非零控制量幅值，单位为千分比；大于 400 的值
 *        会被限制为 400，避免电机起步时跳变过大。
 * @retval 无。
 */
void Motor_SetDeadband(uint16_t deadband_permille)
{
  if (deadband_permille > 400U)
  {
    deadband_permille = 400U;
  }

  motor_deadband = deadband_permille;
}

/**
 * @brief 获取最近一次输出到左轮的控制量。
 * @retval 已经过极性处理和限幅的左轮控制量，范围 [-1000, +1000]。
 */
int16_t Motor_GetLeftCommand(void)
{
  return motor_left_command;
}

/**
 * @brief 获取最近一次输出到右轮的控制量。
 * @retval 已经过极性处理和限幅的右轮控制量，范围 [-1000, +1000]。
 */
int16_t Motor_GetRightCommand(void)
{
  return motor_right_command;
}
