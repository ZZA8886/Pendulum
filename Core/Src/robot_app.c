#include "robot_app.h"
#include "motor.h"
#include "gray.h"
#include "TIM5_Cap.h"

#define ROBOT_AUTO_START                     (0U)
#define ROBOT_CONTROL_PERIOD_MS              (5U)
#define ROBOT_UPRIGHT_HOLD_MS                (180U)
#define ROBOT_BALANCE_HOLD_BEFORE_RUN_MS     (1200U)
#define ROBOT_REARM_HOLD_MS                  (700U)

#define ROBOT_SWING_OPEN_MIN_CMD             (460)
#define ROBOT_SWING_OPEN_MAX_CMD             (600)
#define ROBOT_SWING_OPEN_RAMP_STEP_MS        (700U)
#define ROBOT_SWING_OPEN_RAMP_STEP_CMD       (35U)
#define ROBOT_SWING_OPEN_PUSH_MS             (205U)
#define ROBOT_SWING_OPEN_PULL_MS             (360U)
#define ROBOT_SWING_OPEN_PAUSE_MS            (10U)
#define ROBOT_SWING_OPEN_PAIR_MS             (ROBOT_SWING_OPEN_PUSH_MS + ROBOT_SWING_OPEN_PULL_MS + ROBOT_SWING_OPEN_PAUSE_MS)
#define ROBOT_SWING_OPEN_POSITION_LIMIT      (2800)
#define ROBOT_SWING_FORCE_BACK_MS            (120U)
#define ROBOT_SWING_FORCE_BACK_SIGN          (-1)
#define ROBOT_SWING_OUTPUT_SIGN              (1)
#define ROBOT_SWING_FIRST_DIRECTION          (1)
#define ROBOT_SWING_CAPTURE_ANGLE_DEG        (8.0f)
#define ROBOT_SWING_FORCE_CAPTURE_ANGLE_DEG  (7.5f)
#define ROBOT_SWING_FORCE_CAPTURE_MAX_SPEED_DPS (120.0f)
#define ROBOT_SWING_CAPTURE_MAX_SPEED_DPS    (240.0f)
#define ROBOT_SWING_CAPTURE_STABLE_COUNT     (2U)
#define ROBOT_SWING_TOP_SOFT_ZONE_DEG        (64.0f)
#define ROBOT_SWING_TOP_MAX_CMD              (60)
#define ROBOT_SWING_TOP_BRAKE_SPEED_DPS      (55.0f)
#define ROBOT_SWING_TOP_BRAKE_CMD            (340)
#define ROBOT_SWING_CAPTURE_OVERSPEED_CMD    (0)
#define ROBOT_BALANCE_POSITION_FREE_MS       (400U)
#define ROBOT_BALANCE_POSITION_RELEASE_MS    (1200U)

#define ROBOT_STRAIGHT_TARGET_SPEED_CPS      (220.0f)
#define ROBOT_FINISH_IGNORE_MS               (2500U)
#define ROBOT_FINISH_MIN_POSITION_COUNTS     (800)
#define ROBOT_FINISH_ACTIVE_COUNT            (4U)

#define ROBOT_MODE1_MAX_TIME_MS              (60000U)
#define ROBOT_MODE1_FINISH_IGNORE_MS         (2000U)
#define ROBOT_MODE2_HOLD_OK_MS               (10000U)
#define ROBOT_MODE3_MAX_TIME_MS              (60000U)
#define ROBOT_POSITION_LIMIT_COUNTS          (800)
#define ROBOT_MODE3_TARGET_SPEED_CPS        (180.0f)
#define ROBOT_MODE3_TARGET_DISTANCE_COUNTS  (ROBOT_POSITION_LIMIT_COUNTS * 10)
#define ROBOT_MODE3_FORWARD_COUNT_SIGN      (1)

#define ROBOT_OPEN_RUN_BASE_CMD              (200)
#define ROBOT_LINE_MIDDLE_MASK               (0x3CU)
#define ROBOT_LINE_STOP_ACTIVE_COUNT         (3U)
#define ROBOT_LINE_TURN_GAIN                 (-50.0f)
#define ROBOT_LINE_MAX_TURN_CMD              (90)

#define ROBOT_BUZZER_GPIO_PORT               GPIOD
#define ROBOT_BUZZER_GPIO_PIN                GPIO_PIN_11
#define ROBOT_BUZZER_BEEP_MS                 (1000U)

volatile RobotDebug_t g_robot_debug;

static BalanceController_Config_t robot_control_config;
static uint32_t robot_last_tick_ms = 0U;
static uint32_t robot_state_enter_ms = 0U;
static uint32_t robot_mode_enter_ms = 0U;
static float robot_last_swing_error_deg = 0.0f;
static uint8_t robot_has_swing_sample = 0U;
static uint8_t robot_swing_capture_count = 0U;
static int16_t robot_swing_last_direction = ROBOT_SWING_FIRST_DIRECTION;
static int32_t robot_balance_handoff_position_counts = 0;
static uint8_t robot_active_mode_code = ROBOT_MODE_IDLE;
static volatile uint8_t robot_pending_mode_code = ROBOT_MODE_IDLE;
static uint32_t robot_buzzer_off_tick_ms = 0U;
static uint8_t robot_mode2_buzzer_done = 0U;

/**
 * @brief 返回浮点数的绝对值。
 * @param value 需要取绝对值的输入数值。
 * @retval 输入数值的非负绝对值。
 */
static float Robot_AbsF(float value)
{
  return (value >= 0.0f) ? value : -value;
}

/**
 * @brief 将整数限制在对称范围内。
 * @param value 限幅前的输入数值。
 * @param limit 正数形式的最大幅值，输出范围为 [-limit, +limit]。
 * @retval 限幅后的 int16_t 数值。
 */
static int16_t Robot_LimitI16(int32_t value, int16_t limit)
{
  if (value > limit)
  {
    return limit;
  }

  if (value < -limit)
  {
    return (int16_t)-limit;
  }

  return (int16_t)value;
}

/**
 * @brief 返回浮点数的符号。
 * @param value 需要判断符号的输入数值。
 * @retval value 大于等于 0 时返回 +1，否则返回 -1。
 */
static int16_t Robot_SignF(float value)
{
  return (value >= 0.0f) ? 1 : -1;
}

/**
 * @brief 计算 0 到 360 度环绕角度中的最短有符号误差。
 * @param angle_deg 当前传感器角度，单位为度。
 * @param target_deg 目标角度，单位为度。
 * @details 当前硬件方向为：向车头方向偏时角度小于 180 度，向车尾方向偏时角度大于
 *          180 度。因此使用 target_deg - angle_deg，使正误差代表向车头方向偏。
 * @retval 范围为 [-180, +180] 的角度误差。
 */
static float Robot_WrapAngleError(float angle_deg, float target_deg)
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
 * @brief 判断角度测量值是否处在有效范围内。
 * @param angle_deg TIM5_Cap_GetAngle() 返回的角度值。
 * @retval 角度在 [0, 360] 范围内返回 1，否则返回 0。
 */
static uint8_t Robot_AngleIsValid(float angle_deg)
{
  return ((angle_deg >= 0.0f) && (angle_deg <= 360.0f)) ? 1U : 0U;
}

/**
 * @brief 初始化蜂鸣器输出引脚。
 * @param none 无参数。
 * @details 蜂鸣器接在 PD11，且为高电平响。函数内部打开 GPIOD 时钟，将 PD11 配置为
 *          推挽输出，并默认输出低电平，避免上电后误响。
 * @retval 无。
 */
static void Robot_BuzzerInit(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOD_CLK_ENABLE();

  HAL_GPIO_WritePin(ROBOT_BUZZER_GPIO_PORT, ROBOT_BUZZER_GPIO_PIN, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = ROBOT_BUZZER_GPIO_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(ROBOT_BUZZER_GPIO_PORT, &GPIO_InitStruct);

  HAL_GPIO_WritePin(ROBOT_BUZZER_GPIO_PORT, ROBOT_BUZZER_GPIO_PIN, GPIO_PIN_RESET);
}

/**
 * @brief 关闭蜂鸣器并清除响铃计时。
 * @param none 无参数。
 * @details 清零内部截止时间，同时把 PD11 输出低电平。清零模式、跌倒保护或重新启动模式时调用。
 * @retval 无。
 */
static void Robot_BuzzerStop(void)
{
  robot_buzzer_off_tick_ms = 0U;
  HAL_GPIO_WritePin(ROBOT_BUZZER_GPIO_PORT, ROBOT_BUZZER_GPIO_PIN, GPIO_PIN_RESET);
}

/**
 * @brief 启动一次定时蜂鸣器提示。
 * @param duration_ms 蜂鸣器持续响的时间，单位为毫秒；传入 0 时立即关闭蜂鸣器。
 * @details 本函数不阻塞主循环，只记录关闭时间并把 PD11 拉高。实际关闭由 Robot_BuzzerTask()
 *          周期检查完成，避免影响 5ms 平衡控制周期。
 * @retval 无。
 */
static void Robot_BuzzerStart(uint32_t duration_ms)
{
  if (duration_ms == 0U)
  {
    Robot_BuzzerStop();
    return;
  }

  robot_buzzer_off_tick_ms = HAL_GetTick() + duration_ms;
  HAL_GPIO_WritePin(ROBOT_BUZZER_GPIO_PORT, ROBOT_BUZZER_GPIO_PIN, GPIO_PIN_SET);
}

/**
 * @brief 更新非阻塞蜂鸣器计时状态。
 * @param now_ms 当前 HAL_GetTick() 毫秒计时值。
 * @details 主循环每次进入 RobotApp_Task() 时调用。到达截止时间后自动拉低 PD11。
 * @retval 无。
 */
static void Robot_BuzzerTask(uint32_t now_ms)
{
  if ((robot_buzzer_off_tick_ms != 0U) &&
      ((int32_t)(now_ms - robot_buzzer_off_tick_ms) >= 0))
  {
    Robot_BuzzerStop();
  }
}

/**
 * @brief 判断串口收到的模式码是否为本工程支持的模式。
 * @param mode_code 数据包中的模式码字节。
 * @retval 支持 0x15、0x16、0x17、0x18、0x19 时返回 1，否则返回 0。
 */
static uint8_t Robot_ModeIsValid(uint8_t mode_code)
{
  switch (mode_code)
  {
    case ROBOT_MODE_1:
    case ROBOT_MODE_2:
    case ROBOT_MODE_3:
    case ROBOT_MODE_4:
    case ROBOT_MODE_CLEAR:
      return 1U;

    default:
      return 0U;
  }
}

/**
 * @brief 判断当前模式是否需要摆杆平衡闭环。
 * @param mode_code 当前运行模式码。
 * @retval 模式二、模式三、模式四需要平衡控制时返回 1；模式一和清零模式返回 0。
 */
static uint8_t Robot_ModeNeedsBalance(uint8_t mode_code)
{
  return ((mode_code == ROBOT_MODE_2) ||
          (mode_code == ROBOT_MODE_3) ||
          (mode_code == ROBOT_MODE_4)) ? 1U : 0U;
}

/**
 * @brief 判断当前模式是否为普通小车直行模式。
 * @param mode_code 当前运行模式码。
 * @retval 模式一返回 1，其余模式返回 0。
 */
static uint8_t Robot_ModeIsOpenRun(uint8_t mode_code)
{
  return (mode_code == ROBOT_MODE_1) ? 1U : 0U;
}

/**
 * @brief 判断当前平衡模式是否需要从 A 点行驶到 B 点。
 * @param mode_code 当前运行模式码。
 * @retval 模式三需要平衡行驶时返回 1，其余平衡模式返回 0。
 */
static uint8_t Robot_ModeNeedsBalanceRun(uint8_t mode_code)
{
  return (mode_code == ROBOT_MODE_3) ? 1U : 0U;
}
/**
 * @brief 只保留中间四路灰度传感器的原始状态。
 * @param gray_raw Gray_Read() 返回的 8 位灰度原始掩码，bit0 对应 Gray1，bit7 对应 Gray8。
 * @details 模式一循迹只允许使用 Gray3、Gray4、Gray5、Gray6。调用本函数后，
 *          Gray1、Gray2、Gray7、Gray8 会被强制屏蔽，避免外侧灰度误触发转向。
 * @retval 只包含 Gray3 到 Gray6 的灰度掩码。
 */
static uint8_t Robot_GetMiddleGrayRaw(uint8_t gray_raw)
{
  return (uint8_t)(gray_raw & ROBOT_LINE_MIDDLE_MASK);
}

/**
 * @brief 统计中间四路灰度传感器检测到黑线的数量。
 * @param gray_raw Gray_Read() 返回的 8 位灰度原始掩码，bit0 对应 Gray1，bit7 对应 Gray8。
 * @details 模式一只使用 Gray3、Gray4、Gray5、Gray6 四路，也就是掩码 0x3C。
 * @retval 中间四路中检测到黑线的通道数量，范围 0 到 4。
 */
static uint8_t Robot_CountMiddleGrayActive(uint8_t gray_raw)
{
  uint8_t value = Robot_GetMiddleGrayRaw(gray_raw);
  uint8_t count = 0U;

  for (uint8_t index = 2U; index <= 5U; index++)
  {
    if ((value & (uint8_t)(1U << index)) != 0U)
    {
      count++;
    }
  }

  return count;
}

/**
 * @brief 计算模式一中间四路灰度循迹误差。
 * @param gray_raw Gray_Read() 返回的 8 位灰度原始掩码，bit0 对应 Gray1，bit7 对应 Gray8。
 * @details 只使用 Gray3、Gray4、Gray5、Gray6，权重依次为 -2、-1、+1、+2。
 *          函数返回权重和而不是平均值，避免多路同时检测到黑线时差速被平均得过小。
 *          返回负值表示黑线偏左，返回正值表示黑线偏右；未检测到黑线时返回 0。
 * @retval 中间四路加权线位误差。
 */
static int Robot_GetMiddleGrayError(uint8_t gray_raw)
{
  static const int weights[4] = {-2, -1, 1, 2};
  uint8_t middle_raw = Robot_GetMiddleGrayRaw(gray_raw);
  int sum = 0;

  for (uint8_t index = 0U; index < 4U; index++)
  {
    if ((middle_raw & (uint8_t)(1U << (index + 2U))) != 0U)
    {
      sum += weights[index];
    }
  }

  return sum;
}

/**
 * @brief 返回编码器计数的绝对值。
 * @param counts 有符号编码器计数。
 * @retval 非负计数值；若输入为负数则取反。
 */
static int32_t Robot_AbsCounts(int32_t counts)
{
  return (counts >= 0) ? counts : -counts;
}

/**
 * @brief 根据当前模式更新位置是否满足限制的调试标志。
 * @param enc 最新车轮编码器状态指针，不能为 NULL。
 * @details 模式二要求小车偏离 A 点不超过 10cm。由于当前工程没有轮径和每圈脉冲数，
 *          这里先用 ROBOT_POSITION_LIMIT_COUNTS 表示 10cm 对应的编码器计数，需要
 *          实车标定后修改该宏。
 * @retval 无。
 */
static void Robot_UpdatePositionOk(const WheelEncoder_State_t *enc)
{
  if (enc == NULL)
  {
    return;
  }

  if (robot_active_mode_code == ROBOT_MODE_2)
  {
    g_robot_debug.position_ok =
      (Robot_AbsCounts(enc->average_position_counts) <= ROBOT_POSITION_LIMIT_COUNTS) ? 1U : 0U;
  }
  else
  {
    g_robot_debug.position_ok = 1U;
  }
}

/**
 * @brief 检查摆杆是否已经接近直立，可以切入平衡控制。
 * @param angle_deg 当前摆杆角度，单位为度。
 * @retval 角度误差不超过 enable_angle_deg 时返回 1，否则返回 0。
 */
static uint8_t Robot_UprightWindow(float angle_deg)
{
  float error = Robot_WrapAngleError(angle_deg, robot_control_config.upright_angle_deg);

  return (Robot_AbsF(error) <= robot_control_config.enable_angle_deg) ? 1U : 0U;
}

/**
 * @brief 判断起摆阶段是否已经足够接近 180 度，可以切入平衡控制。
 * @param angle_deg 当前摆锤角度，单位为度。
 * @details 起摆接管窗口单独使用 ROBOT_SWING_CAPTURE_ANGLE_DEG，不使用平衡控制器的 enable_angle_deg，
 *          避免摆锤离 180 度还较远时过早切入平衡。
 * @retval 与 180 度误差小于等于 ROBOT_SWING_CAPTURE_ANGLE_DEG 时返回 1，否则返回 0。
 */
static uint8_t Robot_SwingCaptureWindow(float angle_deg)
{
  float error = Robot_WrapAngleError(angle_deg, 180.0f);
  float speed = g_robot_debug.swing_angle_speed_dps;
  float abs_error = Robot_AbsF(error);
  float abs_speed = Robot_AbsF(speed);

  if (abs_error <= ROBOT_SWING_FORCE_CAPTURE_ANGLE_DEG)
  {
    return (abs_speed <= ROBOT_SWING_FORCE_CAPTURE_MAX_SPEED_DPS) ? 1U : 0U;
  }

  return ((abs_error <= ROBOT_SWING_CAPTURE_ANGLE_DEG) &&
          (abs_speed <= ROBOT_SWING_CAPTURE_MAX_SPEED_DPS)) ? 1U : 0U;
}

/**
 * @brief 进入新的机器人状态并重置该状态的计时。
 * @param state 需要进入的新状态。
 * @retval 无。
 */
static void Robot_EnterState(RobotState_t state)
{
  robot_state_enter_ms = HAL_GetTick();
  g_robot_debug.state = state;
  g_robot_debug.state_elapsed_ms = 0U;
}

/**
 * @brief 清除当前模式的完成、超时和终点标志。
 * @param none 无参数。
 * @retval 无。
 */
static void Robot_ClearModeFlags(void)
{
  g_robot_debug.finish_detected = 0U;
  g_robot_debug.mode_finished = 0U;
  g_robot_debug.mode_timeout = 0U;
  g_robot_debug.position_ok = 1U;
}

/**
 * @brief 停止电机并清空闭环控制器记忆量。
 * @param state 停止后要进入的状态。
 * @retval 无。
 */
/**
 * @brief 计算起摆接管后的平衡位置参考点。
 * @param none 无参数。
 * @details 刚切入平衡时先把当前位置作为参考点，让角度环优先接住摆锤；随后在
 *          ROBOT_BALANCE_POSITION_RELEASE_MS 内把参考点平滑释放回 A 点，避免位置环突然给出单边大指令。
 * @retval 当前控制周期应使用的位置参考点，单位为编码器计数。
 */
static int32_t Robot_CalcBalanceHoldReference(void)
{
  uint32_t elapsed_ms = g_robot_debug.state_elapsed_ms;
  uint32_t release_span_ms;
  uint32_t release_left_ms;

  if (elapsed_ms < ROBOT_BALANCE_POSITION_FREE_MS)
  {
    return robot_balance_handoff_position_counts;
  }

  if (elapsed_ms >= ROBOT_BALANCE_POSITION_RELEASE_MS)
  {
    return 0;
  }

  release_span_ms = ROBOT_BALANCE_POSITION_RELEASE_MS - ROBOT_BALANCE_POSITION_FREE_MS;
  if (release_span_ms == 0U)
  {
    return 0;
  }

  release_left_ms = ROBOT_BALANCE_POSITION_RELEASE_MS - elapsed_ms;

  return (int32_t)(((int64_t)robot_balance_handoff_position_counts *
                    (int64_t)release_left_ms) /
                   (int64_t)release_span_ms);
}

static void Robot_StopAndResetControl(RobotState_t state)
{
  BalanceController_Output_t zero_control = {0};

  Motor_Stop();
  Robot_BuzzerStop();
  BalanceController_Reset();
  BalanceController_SetMotion(0.0f, 0U);
  BalanceController_SetPositionReference(0);
  WheelEncoder_Reset();
  robot_swing_capture_count = 0U;
  robot_balance_handoff_position_counts = 0;
  robot_mode2_buzzer_done = 0U;
  g_robot_debug.encoder = WheelEncoder_GetState();
  g_robot_debug.control = zero_control;
  Robot_EnterState(state);
}

/**
 * @brief 以当前编码器位置作为新的平衡保持点。
 * @param state 进入的位置保持状态，通常为 ROBOT_STATE_FINISHED_BALANCE。
 * @param enc 最新车轮编码器状态指针；若为 NULL，则函数内部重新读取一次编码器状态。
 * @details 模式三到达 1 米终点后调用本函数。函数不会清零编码器，因此 Watch 窗口中仍能看到
 *          从模式三开始行驶以来的累计里程；同时把当前位置设为位置环参考点，使小车在终点附近保持平衡。
 * @retval 无。
 */
static void Robot_EnterBalanceHoldAtCurrentPosition(RobotState_t state, const WheelEncoder_State_t *enc)
{
  WheelEncoder_State_t current_enc;
  int32_t hold_position_counts;

  if (enc != NULL)
  {
    current_enc = *enc;
  }
  else
  {
    current_enc = WheelEncoder_GetState();
  }

  hold_position_counts = current_enc.average_position_counts;
  BalanceController_Reset();
  BalanceController_SetPositionReference(hold_position_counts);
  BalanceController_SetMotion(0.0f, 0U);
  robot_swing_capture_count = 0U;
  robot_balance_handoff_position_counts = hold_position_counts;
  g_robot_debug.encoder = current_enc;
  Robot_EnterState(state);
}

/**
 * @brief 以当前位置作为新的平衡保持点。
 * @param state 进入的位置保持状态，通常为 FINISHED_BALANCE。
 * @details 清零编码器并把位置参考点设为 0，让后续 target_speed 为 0 的平衡控制围绕
 *          当前停车点保持，避免到达 B 点后继续前冲。
 * @retval 无。
 */
static void Robot_EnterBalanceHoldHere(RobotState_t state)
{
  WheelEncoder_Reset();
  BalanceController_Reset();
  BalanceController_SetPositionReference(0);
  BalanceController_SetMotion(0.0f, 0U);
  robot_swing_capture_count = 0U;
  robot_balance_handoff_position_counts = 0;
  g_robot_debug.encoder = WheelEncoder_GetState();
  Robot_EnterState(state);
}

/**
 * @brief 根据摆杆角度和角速度计算摆起阶段电机控制量。
 * @param angle_deg 当前摆杆角度，单位为度。
 * @param dt_s 控制周期，单位为秒。
 * @retval 左右轮相同的摆起控制量，范围为 [-ROBOT_SWING_MAX_CMD, +ROBOT_SWING_MAX_CMD]。
 */
/**
 * @brief 使用开环前后冲击计算起摆阶段的电机控制量。
 * @param angle_deg 当前摆杆角度，单位为度；本函数用它估算摆杆角速度，方便串口或调试器观察。
 * @param dt_s 控制周期，单位为秒；用于角速度估算和编码器速度更新。
 * @details 起摆阶段按固定节拍执行“快速向前、快速向后、短暂停顿”的动作，然后反向重复。
 *          这样可以直接给摆杆注入较大的开环能量；同时用编码器限制车身离 A 点过远。
 * @retval 左右轮相同的起摆控制量，范围为 [-ROBOT_SWING_OPEN_MAX_CMD, +ROBOT_SWING_OPEN_MAX_CMD]。
 */
static int16_t Robot_CalcSwingCommand(float angle_deg, float dt_s)
{
  float upright_error = Robot_WrapAngleError(angle_deg, 180.0f);
  float angle_speed = 0.0f;
  uint32_t elapsed_ms = HAL_GetTick() - robot_state_enter_ms;
  uint32_t phase_ms;
  uint32_t pair_phase_ms;
  uint32_t magnitude;
  int32_t command = 0;
  int16_t pair_direction;
  WheelEncoder_State_t enc;

  if (robot_has_swing_sample == 0U)
  {
    robot_last_swing_error_deg = upright_error;
    robot_has_swing_sample = 1U;
  }

  if (dt_s > 0.0001f)
  {
    angle_speed = (upright_error - robot_last_swing_error_deg) / dt_s;
  }

  robot_last_swing_error_deg = upright_error;
  g_robot_debug.swing_angle_speed_dps = angle_speed;

  WheelEncoder_Update(dt_s);
  enc = WheelEncoder_GetState();
  g_robot_debug.encoder = enc;

  magnitude = ROBOT_SWING_OPEN_MIN_CMD;
  magnitude += (elapsed_ms / ROBOT_SWING_OPEN_RAMP_STEP_MS) * ROBOT_SWING_OPEN_RAMP_STEP_CMD;
  if (magnitude > ROBOT_SWING_OPEN_MAX_CMD)
  {
    magnitude = ROBOT_SWING_OPEN_MAX_CMD;
  }

  if (elapsed_ms < ROBOT_SWING_FORCE_BACK_MS)
  {
    command = (int32_t)ROBOT_SWING_FORCE_BACK_SIGN * (int32_t)magnitude;
  }
  else
  {
    phase_ms = (elapsed_ms - ROBOT_SWING_FORCE_BACK_MS) % (2U * ROBOT_SWING_OPEN_PAIR_MS);
    pair_phase_ms = phase_ms % ROBOT_SWING_OPEN_PAIR_MS;
    pair_direction = (phase_ms < ROBOT_SWING_OPEN_PAIR_MS) ? robot_swing_last_direction : -robot_swing_last_direction;

    if (pair_phase_ms < ROBOT_SWING_OPEN_PUSH_MS)
    {
      command = (int32_t)pair_direction * (int32_t)magnitude;
    }
    else if (pair_phase_ms < (ROBOT_SWING_OPEN_PUSH_MS + ROBOT_SWING_OPEN_PULL_MS))
    {
      command = -(int32_t)pair_direction * (int32_t)magnitude;
    }
    else
    {
      command = 0;
    }
  }

  if (elapsed_ms >= ROBOT_SWING_FORCE_BACK_MS)
  {
    command *= ROBOT_SWING_OUTPUT_SIGN;
  }

  if (Robot_AbsCounts(enc.average_position_counts) > ROBOT_SWING_OPEN_POSITION_LIMIT)
  {
    command = -(int32_t)Robot_SignF((float)enc.average_position_counts) * (int32_t)magnitude;
  }

  if ((Robot_AbsF(upright_error) <= ROBOT_SWING_TOP_SOFT_ZONE_DEG) &&
      (Robot_AbsF(angle_speed) > ROBOT_SWING_TOP_BRAKE_SPEED_DPS))
  {
    command = -(int32_t)Robot_SignF(angle_speed) * ROBOT_SWING_TOP_BRAKE_CMD;
  }
  else if ((Robot_AbsF(upright_error) <= ROBOT_SWING_CAPTURE_ANGLE_DEG) &&
           (Robot_AbsF(angle_speed) > ROBOT_SWING_CAPTURE_MAX_SPEED_DPS))
  {
    command = ROBOT_SWING_CAPTURE_OVERSPEED_CMD;
  }
  else if (Robot_AbsF(upright_error) <= ROBOT_SWING_TOP_SOFT_ZONE_DEG)
  {
    command = (int32_t)Robot_LimitI16(command, ROBOT_SWING_TOP_MAX_CMD);
  }

  return Robot_LimitI16(command, ROBOT_SWING_OPEN_MAX_CMD);
}

/**
 * @brief 获取模式一普通循迹的基础 PWM。
 * @param none 无参数。
 * @details 模式一不使用编码器调速。没有检测到黑线时，左右轮始终使用相同的
 *          ROBOT_OPEN_RUN_BASE_CMD 输出直行；检测到黑线后只在这个基础值上做轻微差速。
 * @retval 模式一基础电机控制量。
 */
static int16_t Robot_GetOpenRunBaseCommand(void)
{
  return ROBOT_OPEN_RUN_BASE_CMD;
}

/**
 * @brief 执行一次模式一灰度循迹开环控制。
 * @param gray_raw 八路灰度传感器原始有效掩码，仅用于调试记录和终点检测。
 * @param dt_s 控制周期，单位为秒；模式一不使用编码器，本参数保留用于接口一致。
 * @details 模式一完全不使用编码器。中间四路没有检测到黑线时，左右轮固定同 PWM 直行；
 *          检测到黑线时按中间四路灰度误差做小幅差速修正，不允许单侧车轮反转。
 * @retval 模式一不使用编码器，返回清零后的编码器状态用于保持调试结构一致。
 */
static WheelEncoder_State_t Robot_RunOpenStraightStep(uint8_t gray_raw, float dt_s)
{
  WheelEncoder_State_t enc = {0};
  BalanceController_Output_t control = {0};
  int16_t base_cmd;
  int line_error;
  uint8_t middle_active_count;
  int16_t turn;
  int16_t left_cmd;
  int16_t right_cmd;

  (void)dt_s;

  middle_active_count = Robot_CountMiddleGrayActive(gray_raw);
  if (middle_active_count == 0U)
  {
    line_error = 0;
    turn = 0;
  }
  else
  {
    line_error = Robot_GetMiddleGrayError(gray_raw);
    turn = Robot_LimitI16((int32_t)((float)line_error * ROBOT_LINE_TURN_GAIN),
                          ROBOT_LINE_MAX_TURN_CMD);
  }

  base_cmd = Robot_GetOpenRunBaseCommand();
  turn = Robot_LimitI16(turn, base_cmd);
  left_cmd = Robot_LimitI16((int32_t)base_cmd + (int32_t)turn, MOTOR_CMD_MAX);
  right_cmd = Robot_LimitI16((int32_t)base_cmd - (int32_t)turn, MOTOR_CMD_MAX);

  Motor_Set(left_cmd, right_cmd);

  control.angle_deg = g_robot_debug.angle_deg;
  control.target_speed_cps = 0.0f;
  control.turn_cmd = (float)turn;
  control.left_cmd = left_cmd;
  control.right_cmd = right_cmd;
  control.position_error_counts = enc.average_position_counts;
  control.straight_position_error_counts = enc.left_total_counts - enc.right_total_counts;
  control.straight_speed_error_cps = enc.left_speed_cps - enc.right_speed_cps;
  control.gray_raw = Robot_GetMiddleGrayRaw(gray_raw);
  control.straight_enable = 0U;
  control.active = 1U;

  g_robot_debug.encoder = enc;
  g_robot_debug.control = control;
  Robot_UpdatePositionOk(&enc);

  return enc;
}

/**
 * @brief 执行一次平衡控制计算并写入电机输出。
 * @param angle_deg 当前摆杆角度，单位为度。
 * @param gray_raw 八路灰度传感器原始有效掩码，仅用于调试记录和终点检测。
 * @param dt_s 控制周期，单位为秒。
 * @retval 最新一次平衡控制器输出。
 */
static BalanceController_Output_t Robot_RunBalanceStep(float angle_deg,
                                                       uint8_t gray_raw,
                                                       float dt_s)
{
  WheelEncoder_State_t enc;
  BalanceController_Output_t control;

  WheelEncoder_Update(dt_s);
  enc = WheelEncoder_GetState();
  control = BalanceController_Update(angle_deg, &enc, gray_raw, dt_s);

  Motor_Set(control.left_cmd, control.right_cmd);

  g_robot_debug.encoder = enc;
  g_robot_debug.control = control;
  Robot_UpdatePositionOk(&enc);

  return control;
}

/**
 * @brief 判断模式三是否已经前进到 1 米目标位置。
 * @param enc 最新车轮编码器状态指针，不能为 NULL。
 * @details 模式三进入行驶阶段时会清零编码器，因此这里直接使用 average_position_counts 作为位移。
 *          ROBOT_MODE3_TARGET_DISTANCE_COUNTS 默认按“800 计数约等于 10cm”换算成 1 米，即 8000 计数。
 *          如果实测向前行驶时计数为负，把 ROBOT_MODE3_FORWARD_COUNT_SIGN 改为 -1。
 * @retval 到达或超过 1 米目标位置返回 1，否则返回 0。
 */
static uint8_t Robot_Mode3DistanceReached(const WheelEncoder_State_t *enc)
{
  int32_t forward_counts;

  if (enc == NULL)
  {
    return 0U;
  }

  forward_counts = enc->average_position_counts * ROBOT_MODE3_FORWARD_COUNT_SIGN;
  if (forward_counts < 0)
  {
    return 0U;
  }

  return (forward_counts >= ROBOT_MODE3_TARGET_DISTANCE_COUNTS) ? 1U : 0U;
}

/**
 * @brief 清零测量量并进入等待状态。
 * @param none 无参数。
 * @details 该函数对应串口 0x19 清零模式：停止电机、清零编码器、清空控制器动态记忆量，
 *          并把当前模式记录为 0x19，方便 Watch 窗口确认清零命令已执行。
 * @retval 无。
 */
static void Robot_ClearAndStop(void)
{
  uint32_t now = HAL_GetTick();

  robot_active_mode_code = ROBOT_MODE_CLEAR;
  robot_mode_enter_ms = now;
  robot_last_tick_ms = now;
  robot_has_swing_sample = 0U;
  robot_last_swing_error_deg = 0.0f;
  robot_swing_last_direction = ROBOT_SWING_FIRST_DIRECTION;
  g_robot_debug.mode_code = ROBOT_MODE_CLEAR;
  g_robot_debug.mode_elapsed_ms = 0U;
  g_robot_debug.swing_angle_speed_dps = 0.0f;
  Robot_ClearModeFlags();
  Robot_StopAndResetControl(ROBOT_STATE_WAIT_START);
}

/**
 * @brief 从指定模式开始一次新的任务流程。
 * @param mode_code 需要启动的模式码，支持 0x15、0x16、0x17、0x18。
 * @details 模式一直接进入普通直行；模式二、三、四先进入摆起流程，捕获到直立窗口后
 *          再切入平衡控制。函数会清零编码器和控制器状态，保证每次任务从 A 点重新计数。
 * @retval 无。
 */
static void Robot_StartMode(uint8_t mode_code)
{
  uint32_t now = HAL_GetTick();

  if (Robot_ModeIsValid(mode_code) == 0U)
  {
    return;
  }

  if (mode_code == ROBOT_MODE_CLEAR)
  {
    Robot_ClearAndStop();
    return;
  }

  robot_active_mode_code = mode_code;
  robot_mode_enter_ms = now;
  robot_last_tick_ms = now;
  robot_has_swing_sample = 0U;
  robot_last_swing_error_deg = 0.0f;
  robot_swing_capture_count = 0U;
  robot_swing_last_direction = ROBOT_SWING_FIRST_DIRECTION;
  robot_balance_handoff_position_counts = 0;
  robot_mode2_buzzer_done = 0U;

  g_robot_debug.mode_code = mode_code;
  g_robot_debug.mode_elapsed_ms = 0U;
  g_robot_debug.swing_angle_speed_dps = 0.0f;
  Robot_ClearModeFlags();

  Motor_Stop();
  Robot_BuzzerStop();
  BalanceController_Reset();
  BalanceController_SetMotion(0.0f, 0U);
  BalanceController_SetPositionReference(0);
  WheelEncoder_Reset();
  g_robot_debug.encoder = WheelEncoder_GetState();

  if (Robot_ModeIsOpenRun(mode_code) != 0U)
  {
    Robot_EnterState(ROBOT_STATE_LINE_RUN);
  }
  else
  {
    Robot_EnterState(ROBOT_STATE_SWING_UP);
  }
}

/**
 * @brief 从中断提交的请求中取出一个待切换模式。
 * @param none 无参数。
 * @details USART1 接收中断只写入 robot_pending_mode_code，主循环在这里短暂关中断后取出
 *          并清空，避免模式切换逻辑在中断中执行。
 * @retval 取出的模式码；若没有请求则返回 ROBOT_MODE_IDLE。
 */
static uint8_t Robot_TakePendingMode(void)
{
  uint32_t primask;
  uint8_t mode_code;

  primask = __get_PRIMASK();
  __disable_irq();
  mode_code = robot_pending_mode_code;
  robot_pending_mode_code = ROBOT_MODE_IDLE;
  if (primask == 0U)
  {
    __enable_irq();
  }

  return mode_code;
}

/**
 * @brief 处理一次串口模式切换请求。
 * @param none 无参数。
 * @details 主循环每次进入 RobotApp_Task() 时调用本函数。若没有待处理请求则不做任何事；
 *          若有请求，则立即重启对应模式或执行清零停止。
 * @retval 无。
 */
static void Robot_ProcessPendingMode(void)
{
  uint8_t mode_code = Robot_TakePendingMode();

  if (mode_code != ROBOT_MODE_IDLE)
  {
    Robot_StartMode(mode_code);
  }
}

/**
 * @brief 初始化完整机器人应用层。
 * @param none 无参数。
 * @details 初始化平衡控制器、TB6612 电机 PWM、TIM3/TIM4 车轮编码器、TIM5 角度采集
 *          和八路灰度传感器。默认 ROBOT_AUTO_START 为 0，上电后等待 USART1 模式包。
 * @retval 所有必要模块启动成功返回 HAL_OK；任一模块初始化失败返回 HAL_ERROR。
 */
HAL_StatusTypeDef RobotApp_Init(void)
{
  robot_control_config = BalanceController_DefaultConfig();
  BalanceController_Init(&robot_control_config);
  Robot_BuzzerInit();

  if (Motor_Init() != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (WheelEncoder_Init() != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (TIM5_Cap_Init() != HAL_OK)
  {
    return HAL_ERROR;
  }

  Gray_Init();
  RobotApp_Reset();
  robot_last_tick_ms = HAL_GetTick();

#if (ROBOT_AUTO_START != 0U)
  RobotApp_Start();
#endif

  return HAL_OK;
}

/**
 * @brief 启动当前模式；没有当前模式时默认启动模式三。
 * @param none 无参数。
 * @details 预留给按键或自动启动使用。串口模式切换更推荐调用 RobotApp_RequestMode()，
 *          因为它会在主循环中安全地执行模式切换。
 * @retval 无。
 */
void RobotApp_Start(void)
{
  uint8_t mode_code = robot_active_mode_code;

  if ((mode_code == ROBOT_MODE_IDLE) || (mode_code == ROBOT_MODE_CLEAR))
  {
    mode_code = ROBOT_MODE_3;
  }

  Robot_StartMode(mode_code);
}

/**
 * @brief 运行非阻塞机器人状态机和控制环。
 * @param none 无参数。
 * @details 在 main 的 while(1) 中持续调用。函数先处理 USART1 提交的模式请求，再按
 *          ROBOT_CONTROL_PERIOD_MS 周期执行传感器读取、摆起、平衡、普通直行、平衡直行、
 *          终点检测、超时保护和跌倒保护。
 * @retval 无。
 */
void RobotApp_Task(void)
{
  uint32_t now;
  uint32_t elapsed_ms;
  float dt_s;
  float angle;
  uint8_t gray_raw;
  uint8_t middle_gray_raw;
  uint8_t middle_gray_active_count;
  int16_t swing_cmd;
  WheelEncoder_State_t enc;

  Robot_ProcessPendingMode();

  now = HAL_GetTick();
  Robot_BuzzerTask(now);
  elapsed_ms = now - robot_last_tick_ms;
  if (elapsed_ms < ROBOT_CONTROL_PERIOD_MS)
  {
    return;
  }

  robot_last_tick_ms = now;
  dt_s = (float)elapsed_ms * 0.001f;

  angle = TIM5_Cap_GetAngle();
  gray_raw = Gray_Read();
  middle_gray_raw = Robot_GetMiddleGrayRaw(gray_raw);
  middle_gray_active_count = Robot_CountMiddleGrayActive(gray_raw);

  g_robot_debug.tick_ms = now;
  g_robot_debug.mode_elapsed_ms = now - robot_mode_enter_ms;
  g_robot_debug.state_elapsed_ms = now - robot_state_enter_ms;
  g_robot_debug.angle_deg = angle;
  g_robot_debug.gray_raw = middle_gray_raw;
  g_robot_debug.gray_active_count = middle_gray_active_count;
  g_robot_debug.gray_error = Robot_GetMiddleGrayError(gray_raw);
  g_robot_debug.gray_all_black =
    (middle_gray_active_count >= ROBOT_LINE_STOP_ACTIVE_COUNT) ? 1U : 0U;

  if ((Robot_ModeNeedsBalance(robot_active_mode_code) != 0U) &&
      (Robot_AngleIsValid(angle) == 0U))
  {
    Robot_StopAndResetControl(ROBOT_STATE_WAIT_START);
    return;
  }

  switch (g_robot_debug.state)
  {
    case ROBOT_STATE_WAIT_START:
      Motor_Stop();
      return;

    case ROBOT_STATE_SWING_UP:
      if (g_robot_debug.state_elapsed_ms < ROBOT_SWING_FORCE_BACK_MS)
      {
        swing_cmd = Robot_LimitI16((int32_t)ROBOT_SWING_FORCE_BACK_SIGN *
                                   (int32_t)ROBOT_SWING_OPEN_MIN_CMD,
                                   ROBOT_SWING_OPEN_MAX_CMD);
        WheelEncoder_Update(dt_s);
        g_robot_debug.encoder = WheelEncoder_GetState();
        Motor_Set(swing_cmd, swing_cmd);
        g_robot_debug.control.left_cmd = swing_cmd;
        g_robot_debug.control.right_cmd = swing_cmd;
        return;
      }

      if (Robot_SwingCaptureWindow(angle) != 0U)
      {
        if (Robot_AbsF(Robot_WrapAngleError(angle, 180.0f)) <= ROBOT_SWING_FORCE_CAPTURE_ANGLE_DEG)
        {
          robot_swing_capture_count = ROBOT_SWING_CAPTURE_STABLE_COUNT;
        }
        else if (robot_swing_capture_count < ROBOT_SWING_CAPTURE_STABLE_COUNT)
        {
          robot_swing_capture_count++;
        }

        if (robot_swing_capture_count >= ROBOT_SWING_CAPTURE_STABLE_COUNT)
        {
          enc = WheelEncoder_GetState();
          robot_balance_handoff_position_counts = enc.average_position_counts;
          BalanceController_Reset();
          BalanceController_SetPositionReference(robot_balance_handoff_position_counts);
          BalanceController_SetMotion(0.0f, 0U);
          Robot_EnterState(ROBOT_STATE_BALANCE_HOLD);
          return;
        }
      }
      else
      {
        robot_swing_capture_count = 0U;
      }

      swing_cmd = Robot_CalcSwingCommand(angle, dt_s);
      Motor_Set(swing_cmd, swing_cmd);
      g_robot_debug.control.left_cmd = swing_cmd;
      g_robot_debug.control.right_cmd = swing_cmd;
      return;

    case ROBOT_STATE_BALANCE_HOLD:
      if (BalanceController_IsAngleSafe(angle) == 0U)
      {
        Robot_StopAndResetControl(ROBOT_STATE_FALLEN);
        return;
      }

      BalanceController_SetPositionReference(Robot_CalcBalanceHoldReference());

      BalanceController_SetMotion(0.0f, 0U);
      (void)Robot_RunBalanceStep(angle, gray_raw, dt_s);

      if ((robot_active_mode_code == ROBOT_MODE_2) &&
          (g_robot_debug.state_elapsed_ms >= ROBOT_MODE2_HOLD_OK_MS))
      {
        if (robot_mode2_buzzer_done == 0U)
        {
          Robot_BuzzerStart(ROBOT_BUZZER_BEEP_MS);
          robot_mode2_buzzer_done = 1U;
        }

        if (g_robot_debug.position_ok != 0U)
        {
          g_robot_debug.mode_finished = 1U;
        }
      }

      if (robot_active_mode_code == ROBOT_MODE_4)
      {
        g_robot_debug.mode_finished = 1U;
      }

      if ((Robot_ModeNeedsBalanceRun(robot_active_mode_code) != 0U) &&
          (g_robot_debug.state_elapsed_ms >= ROBOT_BALANCE_HOLD_BEFORE_RUN_MS))
      {
        WheelEncoder_Reset();
        BalanceController_Reset();
        BalanceController_SetPositionReference(0);
        BalanceController_SetMotion(ROBOT_MODE3_TARGET_SPEED_CPS, 1U);
        Robot_EnterState(ROBOT_STATE_LINE_RUN);
      }
      return;

    case ROBOT_STATE_LINE_RUN:
      if (Robot_ModeIsOpenRun(robot_active_mode_code) != 0U)
      {
        enc = Robot_RunOpenStraightStep(gray_raw, dt_s);

        if (g_robot_debug.mode_elapsed_ms >= ROBOT_MODE1_MAX_TIME_MS)
        {
          g_robot_debug.mode_timeout = 1U;
          Motor_Stop();
          Robot_EnterState(ROBOT_STATE_FINISHED_STOP);
          return;
        }

        if ((g_robot_debug.state_elapsed_ms >= ROBOT_MODE1_FINISH_IGNORE_MS) &&
            (middle_gray_active_count >= ROBOT_LINE_STOP_ACTIVE_COUNT))
        {
          g_robot_debug.finish_detected = 1U;
          g_robot_debug.mode_finished = 1U;
          Robot_BuzzerStart(ROBOT_BUZZER_BEEP_MS);
          Motor_Stop();
          Robot_EnterState(ROBOT_STATE_FINISHED_STOP);
        }
        return;
      }

      if (BalanceController_IsAngleSafe(angle) == 0U)
      {
        Robot_StopAndResetControl(ROBOT_STATE_FALLEN);
        return;
      }

      if ((robot_active_mode_code == ROBOT_MODE_3) &&
          (g_robot_debug.mode_elapsed_ms >= ROBOT_MODE3_MAX_TIME_MS))
      {
        g_robot_debug.mode_timeout = 1U;
        Robot_EnterBalanceHoldHere(ROBOT_STATE_FINISHED_BALANCE);
        return;
      }

        BalanceController_SetMotion(ROBOT_MODE3_TARGET_SPEED_CPS, 1U);
      (void)Robot_RunBalanceStep(angle, gray_raw, dt_s);
      enc = WheelEncoder_GetState();

      if (Robot_Mode3DistanceReached(&enc) != 0U)
      {
        g_robot_debug.finish_detected = 1U;
        g_robot_debug.mode_finished = 1U;
        Robot_EnterBalanceHoldAtCurrentPosition(ROBOT_STATE_FINISHED_BALANCE, &enc);
      }
      return;

    case ROBOT_STATE_FINISHED_STOP:
      Motor_Stop();
      return;

    case ROBOT_STATE_FINISHED_BALANCE:
      if (BalanceController_IsAngleSafe(angle) == 0U)
      {
        Robot_StopAndResetControl(ROBOT_STATE_FALLEN);
        return;
      }

      BalanceController_SetMotion(0.0f, 0U);
      (void)Robot_RunBalanceStep(angle, gray_raw, dt_s);
      return;

    case ROBOT_STATE_FALLEN:
    default:
      Motor_Stop();
      if ((Robot_ModeNeedsBalance(robot_active_mode_code) != 0U) &&
          (Robot_UprightWindow(angle) != 0U) &&
          ((now - robot_state_enter_ms) >= ROBOT_REARM_HOLD_MS))
      {
        RobotApp_Start();
      }
      return;
  }
}

/**
 * @brief 停止机器人并返回等待状态。
 * @param none 无参数。
 * @details 清空摆起采样状态、终点标志、模式标志、车轮编码器和控制器记忆量。手动把小车
 *          放回 A 点后，或开始新一轮调参前可调用本函数。
 * @retval 无。
 */
void RobotApp_Reset(void)
{
  uint32_t now = HAL_GetTick();

  robot_active_mode_code = ROBOT_MODE_IDLE;
  robot_mode_enter_ms = now;
  robot_last_tick_ms = now;
  robot_has_swing_sample = 0U;
  robot_last_swing_error_deg = 0.0f;
  robot_swing_capture_count = 0U;
  robot_swing_last_direction = ROBOT_SWING_FIRST_DIRECTION;
  robot_balance_handoff_position_counts = 0;
  g_robot_debug.mode_code = ROBOT_MODE_IDLE;
  g_robot_debug.mode_elapsed_ms = 0U;
  g_robot_debug.swing_angle_speed_dps = 0.0f;
  Robot_ClearModeFlags();
  Robot_StopAndResetControl(ROBOT_STATE_WAIT_START);
}

/**
 * @brief 向应用层提交一个模式切换请求。
 * @param mode_code 模式码，支持 0x15、0x16、0x17、0x18 和 0x19。
 * @details 本函数可以在 USART1 接收中断中调用。函数只保存模式码，不直接切换状态；
 *          真正的停止、清零或启动会在主循环的 RobotApp_Task() 中执行。
 * @retval 无。
 */
void RobotApp_RequestMode(uint8_t mode_code)
{
  if (Robot_ModeIsValid(mode_code) != 0U)
  {
    robot_pending_mode_code = mode_code;
  }
}
