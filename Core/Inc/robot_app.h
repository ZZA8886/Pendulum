#ifndef __ROBOT_APP_H
#define __ROBOT_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "balance_controller.h"
#include "wheel_encoder.h"

typedef enum
{
  ROBOT_STATE_WAIT_START = 0,
  ROBOT_STATE_SWING_UP,
  ROBOT_STATE_BALANCE_HOLD,
  ROBOT_STATE_LINE_RUN,
  ROBOT_STATE_FINISHED_STOP,
  ROBOT_STATE_FINISHED_BALANCE,
  ROBOT_STATE_FALLEN
} RobotState_t;

typedef enum
{
  ROBOT_MODE_IDLE = 0x00U,
  ROBOT_MODE_1 = 0x15U,
  ROBOT_MODE_2 = 0x16U,
  ROBOT_MODE_3 = 0x17U,
  ROBOT_MODE_4 = 0x18U,
  ROBOT_MODE_CLEAR = 0x19U
} RobotMode_t;

typedef struct
{
  RobotState_t state;
  uint8_t mode_code;
  uint32_t tick_ms;
  uint32_t mode_elapsed_ms;
  uint32_t state_elapsed_ms;
  float angle_deg;
  float swing_angle_speed_dps;
  uint8_t gray_raw;
  uint8_t gray_active_count;
  int gray_error;
  uint8_t gray_all_black;
  uint8_t finish_detected;
  uint8_t mode_finished;
  uint8_t mode_timeout;
  uint8_t position_ok;
  WheelEncoder_State_t encoder;
  BalanceController_Output_t control;
} RobotDebug_t;

extern volatile RobotDebug_t g_robot_debug;

/**
 * @brief 初始化机器人应用层。
 * @param none 无参数。
 * @details 启动电机 PWM、左右轮编码器、TIM5 角度采集、灰度传感器和控制器状态。
 *          默认上电后等待串口模式包，不会自动驱动电机。
 * @retval 全部模块初始化成功返回 HAL_OK，任一必要模块失败返回 HAL_ERROR。
 */
HAL_StatusTypeDef RobotApp_Init(void);

/**
 * @brief 启动当前模式。
 * @param none 无参数。
 * @details 主要预留给按键或自动启动使用。若当前没有有效模式，则默认启动模式三。
 *          串口切换模式时更推荐调用 RobotApp_RequestMode()。
 * @retval 无。
 */
void RobotApp_Start(void);

/**
 * @brief 执行一次机器人非阻塞控制任务。
 * @param none 无参数。
 * @details 在 main 的 while(1) 中循环调用。函数内部按固定周期执行摆起、平衡、直行、
 *          终点检测、超时保护和跌倒保护。
 * @retval 无。
 */
void RobotApp_Task(void);

/**
 * @brief 停止机器人并清空测量状态。
 * @param none 无参数。
 * @details 停止电机、清零编码器、复位平衡控制器，并回到等待启动状态。
 * @retval 无。
 */
void RobotApp_Reset(void);

/**
 * @brief 提交一个模式切换请求。
 * @param mode_code 模式码，支持 0x15、0x16、0x17、0x18 和 0x19。
 * @details 本函数可在 USART1 接收中断中调用，只保存请求，不直接操作电机。实际模式切换
 *          会在主循环的 RobotApp_Task() 中完成。
 * @retval 无。
 */
void RobotApp_RequestMode(uint8_t mode_code);

#ifdef __cplusplus
}
#endif

#endif
