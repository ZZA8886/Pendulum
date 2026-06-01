#ifndef __GRAY_H
#define __GRAY_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define GRAY_CHANNEL_COUNT    (8U)
#define GRAY_ACTIVE_STATE     GPIO_PIN_RESET
#define GRAY_GPIO_PULL        GPIO_PULLUP

/**
 * @brief 将 8 路灰度传感器 GPIO 配置为数字输入。
 * @param 无。
 * @details 当前引脚顺序为 Gray1 到 Gray8；有效电平由 GRAY_ACTIVE_STATE 选择，
 *          输入上下拉模式由 GRAY_GPIO_PULL 选择。
 * @retval 无。
 */
void Gray_Init(void);

/**
 * @brief 读取 8 路灰度传感器状态。
 * @param 无。
 * @details bit0 对应 Gray1，bit7 对应 Gray8；当某一路电平等于
 *          GRAY_ACTIVE_STATE 时，对应位为 1。
 * @retval 8 位有效传感器掩码。
 */
uint8_t Gray_Read(void);

/**
 * @brief 检查 8 路灰度传感器是否全部有效。
 * @param 无。
 * @details 主要用于检测 A/B 点黑圆这类较宽黑色区域。
 * @retval 全部通道有效返回 1，否则返回 0。
 */
uint8_t Gray_AllBlack(void);

/**
 * @brief 统计有效灰度传感器通道数量。
 * @param 无。
 * @retval 有效通道数量，范围 0 到 GRAY_CHANNEL_COUNT。
 */
uint8_t Gray_CountActive(void);

/**
 * @brief 根据灰度传感器计算加权巡线误差。
 * @param 无。
 * @details 负误差表示黑线位于传感器阵列左侧，正误差表示黑线位于右侧，
 *          零表示居中或未检测到线。
 * @retval 巡线控制器使用的加权线位置误差。
 */
int Gray_GetError(void);

#ifdef __cplusplus
}
#endif

#endif
