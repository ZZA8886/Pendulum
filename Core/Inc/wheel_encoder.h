#ifndef __WHEEL_ENCODER_H
#define __WHEEL_ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

typedef struct
{
  int32_t left_total_counts;
  int32_t right_total_counts;
  int16_t left_delta_counts;
  int16_t right_delta_counts;
  float left_speed_cps;
  float right_speed_cps;
  float average_speed_cps;
  int32_t average_position_counts;
} WheelEncoder_State_t;

/**
 * @brief 初始化 TIM3/TIM4 编码器接口。
 * @details 启动 TIM3 CH1/CH2 作为左轮编码器，启动 TIM4 CH1/CH2 作为右轮
 *          编码器，并将计数器清零。
 * @retval HAL_OK 表示两路编码器定时器启动成功，否则返回 HAL_ERROR。
 */
HAL_StatusTypeDef WheelEncoder_Init(void);

/**
 * @brief 清空车轮编码器累计位置和速度。
 * @details 清零 TIM3/TIM4 硬件计数器以及所有软件累计量。
 * @retval 无。
 */
void WheelEncoder_Reset(void);

/**
 * @brief 更新编码器增量和速度估计值。
 * @param dt_s 控制周期，单位为秒，必须大于 0。
 * @details 读取 TIM3/TIM4 计数器，按有符号 16 位差值处理溢出，并更新累计
 *          位置和每秒计数速度。
 * @retval 无。
 */
void WheelEncoder_Update(float dt_s);

/**
 * @brief 获取最新的编码器状态快照。
 * @retval 包含累计计数、增量计数和速度估计值的编码器状态。
 */
WheelEncoder_State_t WheelEncoder_GetState(void);

#ifdef __cplusplus
}
#endif

#endif
