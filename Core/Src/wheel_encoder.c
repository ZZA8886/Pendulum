#include "wheel_encoder.h"
#include "tim.h"

#define WHEEL_ENCODER_LEFT_SIGN    (-1)
#define WHEEL_ENCODER_RIGHT_SIGN   (-1)

static WheelEncoder_State_t encoder_state = {0};
static uint16_t encoder_left_last = 0U;
static uint16_t encoder_right_last = 0U;

/**
 * @brief 启动左右轮编码器定时器接口。
 * @details 启动 TIM3 CH1/CH2 编码器模式作为左轮反馈，启动 TIM4 CH1/CH2
 *          编码器模式作为右轮反馈，然后清空所有硬件计数和软件累计值。
 * @retval HAL_OK 表示两路定时器均启动成功，否则返回 HAL_ERROR。
 */
HAL_StatusTypeDef WheelEncoder_Init(void)
{
  if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL) != HAL_OK)
  {
    return HAL_ERROR;
  }

  WheelEncoder_Reset();

  return HAL_OK;
}

/**
 * @brief 复位编码器计数器、累计值、增量和速度估计。
 * @param 无。
 * @details 在进入新的平衡或行驶阶段前调用，使位置保持和终点距离判断都从
 *          零开始。
 * @retval 无。
 */
void WheelEncoder_Reset(void)
{
  __HAL_TIM_SET_COUNTER(&htim3, 0U);
  __HAL_TIM_SET_COUNTER(&htim4, 0U);

  encoder_left_last = 0U;
  encoder_right_last = 0U;
  encoder_state.left_total_counts = 0;
  encoder_state.right_total_counts = 0;
  encoder_state.left_delta_counts = 0;
  encoder_state.right_delta_counts = 0;
  encoder_state.left_speed_cps = 0.0f;
  encoder_state.right_speed_cps = 0.0f;
  encoder_state.average_speed_cps = 0.0f;
  encoder_state.average_position_counts = 0;
}

/**
 * @brief 刷新左右轮编码器增量计数和速度值。
 * @param dt_s 距离上次更新的时间间隔，单位为秒；调用者应传入实际控制周期，
 *        本工程通常为 0.005 s。
 * @details 读取 TIM3/TIM4 的 16 位计数器，利用自然溢出计算有符号增量，
 *          应用编码器方向符号宏，累计总计数，并计算每秒计数速度。
 * @retval 无。
 */
void WheelEncoder_Update(float dt_s)
{
  uint16_t left_now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
  uint16_t right_now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
  int16_t left_delta = (int16_t)(left_now - encoder_left_last);
  int16_t right_delta = (int16_t)(right_now - encoder_right_last);

  encoder_left_last = left_now;
  encoder_right_last = right_now;

  left_delta = (int16_t)(left_delta * WHEEL_ENCODER_LEFT_SIGN);
  right_delta = (int16_t)(right_delta * WHEEL_ENCODER_RIGHT_SIGN);

  encoder_state.left_delta_counts = left_delta;
  encoder_state.right_delta_counts = right_delta;
  encoder_state.left_total_counts += left_delta;
  encoder_state.right_total_counts += right_delta;

  if (dt_s > 0.0001f)
  {
    encoder_state.left_speed_cps = (float)left_delta / dt_s;
    encoder_state.right_speed_cps = (float)right_delta / dt_s;
  }
  else
  {
    encoder_state.left_speed_cps = 0.0f;
    encoder_state.right_speed_cps = 0.0f;
  }

  encoder_state.average_speed_cps = 0.5f * (encoder_state.left_speed_cps + encoder_state.right_speed_cps);
  encoder_state.average_position_counts = (encoder_state.left_total_counts + encoder_state.right_total_counts) / 2;
}

/**
 * @brief 返回最新车轮编码器状态快照。
 * @param 无。
 * @retval WheelEncoder_State_t，包含累计计数、增量计数、左右轮速度、
 *         平均速度和平均位置。
 */
WheelEncoder_State_t WheelEncoder_GetState(void)
{
  return encoder_state;
}
