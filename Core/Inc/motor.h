#ifndef __MOTOR_H
#define __MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define MOTOR_CMD_MAX            (1000)
#define MOTOR_DEFAULT_DEADBAND   (80)

/**
 * @brief 初始化 TB6612 电机输出。
 * @details 启动 TIM1 CH1/CH2 PWM 输出，清空左右电机方向引脚，
 *          并将两路 PWM 占空比置零。
 * @retval HAL_OK 表示两路 PWM 均启动成功，否则返回 HAL_ERROR。
 */
HAL_StatusTypeDef Motor_Init(void);

/**
 * @brief 设置左右轮电机控制量。
 * @param left_permille 左轮控制量，单位为千分比，范围 -1000 到 +1000。
 *        按默认接线约定，正值表示左轮向前。
 * @param right_permille 右轮控制量，单位为千分比，范围 -1000 到 +1000。
 *        按默认接线约定，正值表示右轮向前。
 * @details 函数会自动限幅、设置方向引脚，并写入 TIM1 CH1/CH2 PWM
 *          比较值。控制量为 0 时电机停止/滑行。
 * @retval 无。
 */
void Motor_Set(int16_t left_permille, int16_t right_permille);

/**
 * @brief 立即停止左右两个电机。
 * @details 将两路 PWM 占空比置零，并清空所有 TB6612 方向控制引脚。
 * @retval 无。
 */
void Motor_Stop(void);

/**
 * @brief 设置克服静摩擦所需的最小非零输出。
 * @param deadband_permille 最小输出幅值，单位为千分比；传入 0 表示关闭补偿。
 *        大于 400 的值会被限制为 400，避免起步输出突变过大。
 * @retval 无。
 */
void Motor_SetDeadband(uint16_t deadband_permille);

/**
 * @brief 读取最近一次限幅后的左轮电机控制量。
 * @retval 左轮控制量，范围 -1000 到 +1000。
 */
int16_t Motor_GetLeftCommand(void);

/**
 * @brief 读取最近一次限幅后的右轮电机控制量。
 * @retval 右轮控制量，范围 -1000 到 +1000。
 */
int16_t Motor_GetRightCommand(void);

#ifdef __cplusplus
}
#endif

#endif
