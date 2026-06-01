#ifndef __TIM5_CAP_H
#define __TIM5_CAP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define TIM5_CAP_RESOLUTION       (4098.0f)
#define TIM5_CAP_INVALID_VALUE    (0.0f)

extern volatile uint32_t period_count;
extern volatile uint32_t high_level_count;

/**
 * @brief 配置并启动 PA0 上的 TIM5 PWM 输入捕获。
 * @param 无。
 * @details 将 PA0 配置为 TIM5_CH1 复用功能，配置 TIM5 CH1 上升沿周期捕获和
 *          CH2 下降沿高电平捕获，并设置 CH1 上升沿复位从模式；随后清空旧数据
 *          并启动捕获。
 * @retval 配置和启动成功返回 HAL_OK，否则返回 HAL_ERROR。
 */
HAL_StatusTypeDef TIM5_Cap_Init(void);

/**
 * @brief 启动 TIM5 捕获，但不重新配置通道参数。
 * @param 无。
 * @retval 启动成功返回 HAL_OK，否则返回失败启动调用给出的 HAL 错误状态。
 */
HAL_StatusTypeDef TIM5_Cap_Start(void);

/**
 * @brief 停止 TIM5 捕获通道。
 * @param 无。
 * @retval 两个通道均停止成功返回 HAL_OK，否则返回遇到的第一个 HAL 错误状态。
 */
HAL_StatusTypeDef TIM5_Cap_Stop(void);

/**
 * @brief 检查是否已捕获至少一帧有效 PWM 数据。
 * @param 无。
 * @retval 若有效周期和高电平计数可用返回 1，否则返回 0。
 */
uint8_t TIM5_Cap_IsReady(void);

/**
 * @brief 获取最近一次捕获的 PWM 周期计数。
 * @param 无。
 * @retval PA0 上两个上升沿之间的 TIM5 计数值。
 */
uint32_t TIM5_Cap_GetPeriodCount(void);

/**
 * @brief 获取最近一次捕获的 PWM 高电平计数。
 * @param 无。
 * @retval PA0 上升沿到下降沿之间的 TIM5 计数值。
 */
uint32_t TIM5_Cap_GetHighLevelCount(void);

/**
 * @brief 获取已接收的捕获更新次数。
 * @param 无。
 * @retval 捕获回调已接收的有效 PWM 帧数量。
 */
uint32_t TIM5_Cap_GetUpdateCount(void);

/**
 * @brief 设置 TIM5_Cap_GetAngle() 使用的角度零点偏移。
 * @param zero_offset_deg 机械零点偏移，单位为度；函数会将其归一化到 [0, 360)。
 * @retval 无。
 */
void TIM5_Cap_SetZeroOffset(float zero_offset_deg);

/**
 * @brief 获取当前角度零点偏移。
 * @param 无。
 * @retval 已归一化的零点偏移，单位为度。
 */
float TIM5_Cap_GetZeroOffset(void);

/**
 * @brief 将最新 PWM 占空比转换为编码器原始计数。
 * @param 无。
 * @details 使用 high_level_count / period_count 和 TIM5_CAP_RESOLUTION 计算。
 * @retval 原始编码器值，范围 [0, TIM5_CAP_RESOLUTION - 1]；若没有有效帧则返回
 *         TIM5_CAP_INVALID_VALUE。
 */
float TIM5_Cap_GetEncoderValue(void);

/**
 * @brief 获取最新摆杆角度。
 * @param 无。
 * @details 对 Get_Position(1) 的便捷封装。
 * @retval 角度范围 [0, 360)；捕获无效时返回 TIM5_CAP_INVALID_VALUE。
 */
float TIM5_Cap_GetAngle(void);

/**
 * @brief 对多个 PWM 原始样本求平均并转换为角度。
 * @param times 需要平均的样本数量；传入 0 时按 1 个样本处理。
 * @retval 角度范围 [0, 360)；若所有样本均无效则返回 TIM5_CAP_INVALID_VALUE。
 */
float Get_Position(uint16_t times);

/**
 * @brief TIM5 输入捕获回调处理主体。
 * @param htim HAL_TIM_IC_CaptureCallback() 传入的 HAL 定时器句柄。
 * @details 在全局 HAL 捕获回调中调用本函数。本函数只接收 TIM5 CH1 捕获事件，
 *          随后保存周期计数和高电平计数。
 * @retval 无。
 */
void TIM5_Cap_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim);

#ifdef __cplusplus
}
#endif

#endif
