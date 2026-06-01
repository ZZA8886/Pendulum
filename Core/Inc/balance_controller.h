#ifndef __BALANCE_CONTROLLER_H
#define __BALANCE_CONTROLLER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "wheel_encoder.h"

typedef struct
{
  float upright_angle_deg;
  float enable_angle_deg;
  float fall_angle_deg;
  float balance_kp;
  float balance_kd;
  float speed_kp;
  float speed_kd;
  float position_kp;
  float straight_position_kp;
  float straight_speed_kd;
  float max_motion_angle_deg;
  int32_t position_reference_counts;
  int16_t max_motor_cmd;
  int16_t max_turn_cmd;
  int8_t motor_sign;
} BalanceController_Config_t;

typedef struct
{
  float angle_deg;
  float angle_error_deg;
  float angle_speed_dps;
  float motion_angle_offset_deg;
  float target_speed_cps;
  float balance_cmd;
  float speed_cmd;
  float position_cmd;
  float turn_cmd;
  int16_t left_cmd;
  int16_t right_cmd;
  int32_t position_error_counts;
  int32_t straight_position_error_counts;
  float straight_speed_error_cps;
  uint8_t gray_raw;
  uint8_t straight_enable;
  uint8_t active;
} BalanceController_Output_t;

/**
 * @brief 获取一组偏保守的默认控制器参数。
 * @details 默认值适合作为后轮两驱四轮小车的安全起调点。角度约定为：
 *          摆杆直立时为 180 度，向车头方向偏时小于 180 度，向车尾方向偏时大于
 *          180 度。
 *          直行阶段不使用灰度循迹，而是用左右编码器速度差和累计路程差做同步修正。
 * @retval 默认控制器配置。可复制后修改字段，再传入 BalanceController_Init()。
 */
BalanceController_Config_t BalanceController_DefaultConfig(void);

/**
 * @brief 初始化平衡控制器参数和动态状态。
 * @param config 用户配置指针；若传入 NULL，则使用
 *        BalanceController_DefaultConfig() 返回的默认配置。
 * @retval 无。
 */
void BalanceController_Init(const BalanceController_Config_t *config);

/**
 * @brief 复位控制器动态记忆量。
 * @details 清空角度微分记忆和首采样标志。摆起进入平衡、跌倒后重启或阶段切换时
 *          应调用。
 * @retval 无。
 */
void BalanceController_Reset(void);

/**
 * @brief 设置后续控制周期使用的外环运动目标。
 * @param target_speed_cps 期望平均轮速，单位为编码器计数/秒；正值表示让小车向前运动。
 * @param straight_enable 置 1 表示启用左右编码器同步直行修正，置 0 表示围绕当前
 *        位置原地平衡。
 * @retval 无。
 */
void BalanceController_SetMotion(float target_speed_cps, uint8_t straight_enable);

/**
 * @brief 设置位置保持参考点。
 * @param position_reference_counts 位置参考点，单位为编码器计数。
 * @details 当目标速度接近 0 时，控制器会以该参考点为基准做位置保持。
 *          进入 A 点平衡、B 点停稳或自由模式切换时，应按需要更新该参考点。
 * @retval 无。
 */
void BalanceController_SetPositionReference(int32_t position_reference_counts);

/**
 * @brief 计算一个控制周期的左右轮电机控制量。
 * @param angle_deg 当前摆杆角度，单位为度；180 度表示直立。
 * @param enc 最新车轮编码器状态指针，不能为 NULL。
 * @param gray_raw 八位灰度传感器值，bit0 对应 Gray1，bit7 对应 Gray8；仅用于
 *        调试记录和终点黑圆检测，不参与直行转向控制。
 * @param dt_s 控制周期，单位为秒。
 * @retval 控制器输出，包含电机控制量以及 Watch 窗口调试所需的关键中间量。
 */
BalanceController_Output_t BalanceController_Update(float angle_deg,
                                                    const WheelEncoder_State_t *enc,
                                                    uint8_t gray_raw,
                                                    float dt_s);

/**
 * @brief 判断当前角度是否处于安全平衡范围内。
 * @param angle_deg 当前摆杆角度，单位为度。
 * @retval 若 abs(angle - upright) 不超过 fall_angle_deg 返回 1，否则返回 0。
 */
uint8_t BalanceController_IsAngleSafe(float angle_deg);

#ifdef __cplusplus
}
#endif

#endif
