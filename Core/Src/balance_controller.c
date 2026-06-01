#include "balance_controller.h"

#define BALANCE_MIN_DRIVE_ENABLE_ANGLE_DEG   (1.2f)
#define BALANCE_MIN_DRIVE_FULL_ANGLE_DEG     (5.0f)
#define BALANCE_MIN_DRIVE_CMD                (180.0f)
#define BALANCE_MAX_DRIVE_CMD                (320.0f)
#define BALANCE_RETURN_SPEED_PRODUCT_LIMIT   (60.0f)

static BalanceController_Config_t balance_cfg;
static float balance_last_error_deg = 0.0f;
static uint8_t balance_has_last_sample = 0U;
static float balance_target_speed_cps = 0.0f;
static uint8_t balance_straight_enable = 0U;
static int32_t balance_position_reference_counts = 0;

/**
 * @brief 返回浮点数的绝对值。
 * @param value 输入值。
 * @retval 输入值的绝对值。
 */
static float Balance_AbsF(float value)
{
  return (value >= 0.0f) ? value : -value;
}

/**
 * @brief 返回浮点数的符号。
 * @param value 输入值。
 * @retval value 大于等于 0 时返回 +1.0f，否则返回 -1.0f。
 */
static float Balance_SignF(float value)
{
  return (value >= 0.0f) ? 1.0f : -1.0f;
}

/**
 * @brief 将浮点数限制在对称范围内。
 * @param value 输入值。
 * @param limit 正数形式的对称限幅值，输出范围为 [-limit, +limit]。
 * @retval 限幅后的数值。
 */
static float Balance_LimitF(float value, float limit)
{
  if (value > limit)
  {
    return limit;
  }

  if (value < -limit)
  {
    return -limit;
  }

  return value;
}

/**
 * @brief 将浮点数限幅并转换为 int16_t。
 * @param value 输入值。
 * @param limit 正数形式的整数对称限幅值。
 * @retval 范围为 [-limit, +limit] 的整数输出。
 */
static int16_t Balance_LimitI16(float value, int16_t limit)
{
  if (value > (float)limit)
  {
    return limit;
  }

  if (value < -(float)limit)
  {
    return (int16_t)-limit;
  }

  return (int16_t)value;
}

/**
 * @brief 计算 0 到 360 度环绕角度中的最短有符号误差。
 * @param angle_deg 实测角度，单位为度。
 * @param target_deg 目标角度，单位为度。
 * @details 适配当前角度传感器方向：向车头方向偏时角度小于 180，向车尾方向偏时
 *          角度大于 180。因此返回 target_deg - angle_deg，使正误差代表向车头方向偏。
 * @retval target_deg - angle_deg 的有符号误差，范围 [-180, +180]。
 */
static float Balance_WrapAngleError(float angle_deg, float target_deg)
{
  float error = target_deg - angle_deg;

  while (error > 180.0f)
  {
    error -= 360.0f;
  }

  while (error < -180.0f)
  {
    error += 360.0f;
  }

  return error;
}

/**
 * @brief 构造默认平衡控制参数。
 * @param 无。
 * @details 默认值刻意设置得较保守，便于安全起调。直行阶段通过左右编码器速度差
 *          和累计路程差做同步修正，不再使用灰度传感器循迹。
 * @retval BalanceController_Config_t，包含默认增益、限幅和角度窗口。
 */
BalanceController_Config_t BalanceController_DefaultConfig(void)
{
  BalanceController_Config_t config;

  config.upright_angle_deg = 180.0f;
  config.enable_angle_deg = 20.0f;
  config.fall_angle_deg = 20.0f;
  config.balance_kp = 160.0f;
  config.balance_kd = 16.0f;

  config.speed_kp = 0.004f;
  config.speed_kd = 0.018f;

  config.position_kp = 0.0018f;
  config.straight_position_kp = 0.080f;
  config.straight_speed_kd = 0.030f;
  config.max_motion_angle_deg = 3.0f;
  config.position_reference_counts = 0;
  config.max_motor_cmd = 600;


  config.max_turn_cmd = 100;
  config.motor_sign = 1;

  return config;
}

/**
 * @brief 初始化控制器配置并清空动态记忆量。
 * @param config 用户提供的参数指针；若为 NULL，则加载
 *        BalanceController_DefaultConfig()。
 * @details 外设初始化后调用一次即可；只有在运行时整体切换参数组时才需要再次调用。
 * @retval 无。
 */
void BalanceController_Init(const BalanceController_Config_t *config)
{
  if (config != NULL)
  {
    balance_cfg = *config;
  }
  else
  {
    balance_cfg = BalanceController_DefaultConfig();
  }

  balance_position_reference_counts = balance_cfg.position_reference_counts;
  BalanceController_Reset();
  BalanceController_SetMotion(0.0f, 0U);
}

/**
 * @brief 清空控制器内部微分和首采样状态。
 * @param 无。
 * @details 进入新阶段、摆起捕获成功、跌倒恢复或编码器复位后调用。本函数不会
 *          改变已配置的增益，也不会改变当前运动目标。
 * @retval 无。
 */
void BalanceController_Reset(void)
{
  balance_last_error_deg = 0.0f;
  balance_has_last_sample = 0U;
}

/**
 * @brief 设置期望前进速度和编码器直行同步使能标志。
 * @param target_speed_cps 期望平均轮速，单位为编码器计数/秒；正值表示前进。
 * @param straight_enable 非零表示启用左右轮编码器同步修正；零表示关闭该修正，
 *        用于原地平衡。
 * @details 设置值会被锁存，并在后续 BalanceController_Update() 调用中使用。
 * @retval 无。
 */
void BalanceController_SetMotion(float target_speed_cps, uint8_t straight_enable)
{
  balance_target_speed_cps = target_speed_cps;
  balance_straight_enable = (straight_enable != 0U) ? 1U : 0U;
}

/**
 * @brief 设置位置保持参考点。
 * @param position_reference_counts 位置参考点，单位为编码器计数。
 * @details 当目标速度接近 0 时，控制器会以该参考点作为位置保持中心。
 * @retval 无。
 */
void BalanceController_SetPositionReference(int32_t position_reference_counts)
{
  balance_position_reference_counts = position_reference_counts;
  balance_cfg.position_reference_counts = position_reference_counts;
}

/**
 * @brief 计算一次闭环平衡和编码器直行同步输出。
 * @param angle_deg TIM5_Cap_GetAngle() 返回的当前摆杆角度，单位为度；180 度表示直立。
 * @param enc 最新车轮编码器状态指针；若为 NULL，函数返回未激活的零输出。
 * @param gray_raw 八位灰度传感器原始有效掩码；本函数只保存该值用于调试，不使用
 *        灰度值进行循迹或转向控制。
 * @param dt_s 实际控制周期，单位为秒；过小的值会返回未激活零输出，以避免微分突变。
 * @details 控制器综合角度 PD 环、平均轮速阻尼、可选位置保持和可选左右轮编码器
 *          同步修正。若左轮累计/速度大于右轮，则修正项会减小左轮输出并增大右轮
 *          输出，使两轮速度和里程重新一致。
 * @retval BalanceController_Output_t，包含输出控制量和调试中间量。
 */
/**
 * @brief 在摆杆已经明显偏离时给电机补足最低追杆输出。
 * @param drive 线性控制器计算出的原始前后驱动量。
 * @param angle_error_deg 当前目标角和实测角之间的误差，单位为度。
 * @param angle_speed_dps 角度误差变化速度，单位为度/秒。
 * @details 当摆杆离平衡点超过 BALANCE_MIN_DRIVE_ENABLE_ANGLE_DEG 且原始输出过小时，
 *          按误差方向补到最低驱动力，避免 1 到 5 度附近因为摩擦、间隙或阻尼抵消导致小车不动。
 *          如果摆杆已经明显朝平衡点回摆，则不强行补偿，避免把摆杆反向甩过头。
 * @retval 经过最低追杆输出补偿后的驱动量。
 */
static float Balance_ApplyMinimumAngleDrive(float drive,
                                            float angle_error_deg,
                                            float angle_speed_dps)
{
  float abs_error = Balance_AbsF(angle_error_deg);
  float min_drive;
  float scale;

  if (abs_error <= BALANCE_MIN_DRIVE_ENABLE_ANGLE_DEG)
  {
    return drive;
  }

  if ((angle_error_deg * angle_speed_dps) < -BALANCE_RETURN_SPEED_PRODUCT_LIMIT)
  {
    return drive;
  }

  if (abs_error >= BALANCE_MIN_DRIVE_FULL_ANGLE_DEG)
  {
    min_drive = BALANCE_MAX_DRIVE_CMD;
  }
  else
  {
    scale = (abs_error - BALANCE_MIN_DRIVE_ENABLE_ANGLE_DEG) /
            (BALANCE_MIN_DRIVE_FULL_ANGLE_DEG - BALANCE_MIN_DRIVE_ENABLE_ANGLE_DEG);
    min_drive = BALANCE_MIN_DRIVE_CMD +
                scale * (BALANCE_MAX_DRIVE_CMD - BALANCE_MIN_DRIVE_CMD);
  }

  if (Balance_AbsF(drive) >= min_drive)
  {
    return drive;
  }

  return Balance_SignF(angle_error_deg) * min_drive;
}

BalanceController_Output_t BalanceController_Update(float angle_deg,
                                                    const WheelEncoder_State_t *enc,
                                                    uint8_t gray_raw,
                                                    float dt_s)
{
  BalanceController_Output_t out;
  float speed_error;
  float motion_offset = 0.0f;
  float target_angle;
  float angle_error;
  float angle_speed = 0.0f;
  float straight_correction;
  float drive;
  float turn = 0.0f;
  float left;
  float right;

  out.angle_deg = angle_deg;
  out.angle_error_deg = 0.0f;
  out.angle_speed_dps = 0.0f;
  out.motion_angle_offset_deg = 0.0f;
  out.target_speed_cps = balance_target_speed_cps;
  out.balance_cmd = 0.0f;
  out.speed_cmd = 0.0f;
  out.position_cmd = 0.0f;
  out.turn_cmd = 0.0f;
  out.left_cmd = 0;
  out.right_cmd = 0;
  out.position_error_counts = 0;
  out.straight_position_error_counts = 0;
  out.straight_speed_error_cps = 0.0f;
  out.gray_raw = gray_raw;
  out.straight_enable = balance_straight_enable;
  out.active = 0U;

  if ((enc == NULL) || (dt_s <= 0.0001f))
  {
    return out;
  }

  out.position_error_counts = enc->average_position_counts - balance_position_reference_counts;
  out.straight_position_error_counts = enc->left_total_counts - enc->right_total_counts;
  out.straight_speed_error_cps = enc->left_speed_cps - enc->right_speed_cps;

  speed_error = enc->average_speed_cps - balance_target_speed_cps;
  motion_offset = balance_cfg.speed_kp * speed_error;

  if (Balance_AbsF(balance_target_speed_cps) < 1.0f)
  {
    motion_offset += balance_cfg.position_kp * (float)out.position_error_counts;
  }

  motion_offset = Balance_LimitF(motion_offset, balance_cfg.max_motion_angle_deg);
  target_angle = balance_cfg.upright_angle_deg + motion_offset;
  angle_error = Balance_WrapAngleError(angle_deg, target_angle);

  if (balance_has_last_sample == 0U)
  {
    balance_last_error_deg = angle_error;
    balance_has_last_sample = 1U;
  }

  angle_speed = (angle_error - balance_last_error_deg) / dt_s;

  out.angle_error_deg = angle_error;
  out.angle_speed_dps = angle_speed;
  out.motion_angle_offset_deg = motion_offset;
  out.balance_cmd = balance_cfg.balance_kp * angle_error + balance_cfg.balance_kd * angle_speed;
  out.speed_cmd = -balance_cfg.speed_kd * enc->average_speed_cps;

  out.position_cmd = 0.0f;

  if (balance_straight_enable != 0U)
  {
    straight_correction =
      balance_cfg.straight_position_kp * (float)out.straight_position_error_counts +
      balance_cfg.straight_speed_kd * out.straight_speed_error_cps;
    turn = Balance_LimitF(-straight_correction, (float)balance_cfg.max_turn_cmd);
  }

  drive = out.balance_cmd + out.speed_cmd + out.position_cmd;
  drive = Balance_ApplyMinimumAngleDrive(drive, angle_error, angle_speed);
  drive *= (float)balance_cfg.motor_sign;

  left = drive + turn;
  right = drive - turn;

  out.turn_cmd = turn;
  out.left_cmd = Balance_LimitI16(left, balance_cfg.max_motor_cmd);
  out.right_cmd = Balance_LimitI16(right, balance_cfg.max_motor_cmd);
  out.active = 1U;

  balance_last_error_deg = angle_error;

  return out;
}

/**
 * @brief 判断当前角度是否仍可用于平衡恢复。
 * @param angle_deg 当前摆杆角度，单位为度。
 * @details 允许范围由 upright_angle_deg 附近的 fall_angle_deg 配置；误差会正确
 *          处理 0/360 度环绕。
 * @retval 角度处于安全范围内返回 1，否则返回 0。
 */
uint8_t BalanceController_IsAngleSafe(float angle_deg)
{
  float error = Balance_WrapAngleError(angle_deg, balance_cfg.upright_angle_deg);

  return (Balance_AbsF(error) <= balance_cfg.fall_angle_deg) ? 1U : 0U;
}
