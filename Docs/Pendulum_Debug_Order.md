# 车载倒立摆调试顺序

这套代码当前是自动启动流程：`ROBOT_AUTO_START` 在 `Core/Src/robot_app.c` 中为 `1`，上电初始化成功后会自动进入 `ROBOT_STATE_SWING_UP`。如果你后面加按键启动，把它改成 `0`，按键处理中调用 `RobotApp_Start()`。

## 1. 先编译并用 ST-Link 下载

1. 接线确认：ST-Link 的 `SWDIO`、`SWCLK`、`GND` 接到主控板；主控板自行供电时，ST-Link 仍要共地；如果 TB6612 模块有 `STBY`，必须拉高。
2. 在 VS Code 左侧选择“运行和调试”，配置选 `Debug STM32 with ST-LINK`。
3. 按 `F5` 会先执行 `CMake: build firmware`，再通过 ST-Link GDB Server 下载 `build/Debug/Pendulum.elf` 并停在 `main`。
4. 只想下载不调试时，执行任务 `Flash STM32 with ST-LINK`，它会下载 `build/Debug/Pendulum.hex` 并复位。
5. 如果下载失败，先检查 ST-Link 固件、目标板供电、SWD 接线、芯片型号是否为 `STM32F407ZG`。

## 2. 第一次必须架空后轮

第一次下载后，把小车架空，让两个后轮悬空。调试器 Watch 里先加这些变量：

- `g_robot_debug.state`
- `g_robot_debug.angle_deg`
- `g_robot_debug.swing_angle_speed_dps`
- `g_robot_debug.gray_raw`
- `g_robot_debug.gray_active_count`
- `g_robot_debug.encoder.left_delta_counts`
- `g_robot_debug.encoder.right_delta_counts`
- `g_robot_debug.encoder.average_speed_cps`
- `g_robot_debug.encoder.average_position_counts`
- `g_robot_debug.control.straight_position_error_counts`
- `g_robot_debug.control.straight_speed_error_cps`
- `g_robot_debug.control.left_cmd`
- `g_robot_debug.control.right_cmd`
- `g_robot_debug.control.turn_cmd`
- `g_robot_debug.finish_detected`

## 3. 先校验角度传感器

摆杆直立时：

- `g_robot_debug.angle_deg` 应接近 `180`
- 向车头方向偏时应小于 `180`
- 向车尾方向偏时应大于 `180`

如果直立不是 180 附近，先调 `Core/Src/TIM5_Cap.c` 里的 `TIM5_CAP_DEFAULT_ZERO_OFFSET`，或者运行时调用 `TIM5_Cap_SetZeroOffset()`。角度关系没对之前，不要继续调电机闭环。

## 4. 再校验电机方向

短时间手动调用：

```c
Motor_Set(200, 200);
```

期望两个后轮都让小车向前。哪一路反了，就在 `Core/Src/motor.c` 中改对应宏：

```c
#define MOTOR_LEFT_POLARITY  (-1)
#define MOTOR_RIGHT_POLARITY (-1)
```

只改方向错误的那一路。检查完恢复由 `RobotApp_Task()` 控制。

## 5. 校验编码器方向

小车架空或轻推向前，观察：

- `g_robot_debug.encoder.left_delta_counts` 应为正
- `g_robot_debug.encoder.right_delta_counts` 应为正

哪一路反了，就在 `Core/Src/wheel_encoder.c` 中改对应宏：

```c
#define WHEEL_ENCODER_LEFT_SIGN  (-1)
#define WHEEL_ENCODER_RIGHT_SIGN (-1)
```

电机正方向和编码器正方向必须都统一为“向前为正”，否则平衡控制会越控越倒。

## 6. 校验 8 路灰度传感器

当前方案中，灰度传感器只用于检测终点 B 点黑圆，不再参与循迹转向。把黑线或黑圆依次放到探头下面，观察：

- `g_robot_debug.gray_raw` 的 bit0 到 bit7 对应 Gray1 到 Gray8
- 压到 A/B 黑圆时 `g_robot_debug.gray_active_count` 应明显增大，通常应达到 6 到 8

如果黑白反了，改 `Core/Inc/gray.h`：

```c
#define GRAY_ACTIVE_STATE GPIO_PIN_SET
```

如果某一路始终不变，优先查 CubeMX 引脚名、排线、传感器供电和地线。

## 7. 调通自动摆起

当前流程上电后会进入：

```text
ROBOT_STATE_SWING_UP
```

先架空测试。轻轻拨动摆杆，观察 `swing_angle_speed_dps` 和左右电机命令是否随摆动方向变化。摆杆接近直立窗口后，状态应切到：

```text
ROBOT_STATE_BALANCE_HOLD
```

如果摆起太猛，降低 `ROBOT_SWING_MAX_CMD` 或 `ROBOT_SWING_SPEED_GAIN`。如果摆不起来，先小幅增加 `ROBOT_SWING_MIN_CMD`，每次改 20 到 40。

## 8. 只调原地平衡

让小车落地，但先不要放到赛道上。扶摆杆接近直立，让程序进入 `ROBOT_STATE_BALANCE_HOLD`。先只调 `Core/Src/balance_controller.c` 的默认参数：

- `balance_kp`：反应慢、拉不住就加；高频抖动明显就减
- `balance_kd`：倒得快、刹不住就加；电机尖叫或抖动就减
- `speed_kd`：小车越跑越远就加；动作明显发木就减
- `position_kp`：原地漂移明显再小幅增加；增加过大会来回找位置

一次只改 10% 到 20%。目标是原地能稳定超过 10 秒，且车身位置偏移先控制在 20 cm 内，再追求 10 cm。

## 9. 最后再调编码器直行前进

原地平衡稳定后，才让它进入：

```text
ROBOT_STATE_LINE_RUN
```

这个状态名仍叫 `LINE_RUN`，但当前逻辑已经不使用灰度循迹；小车靠左右编码器速度和累计路程同步来保持直行。直行阶段重点观察：

- `g_robot_debug.control.turn_cmd`
- `g_robot_debug.control.straight_position_error_counts`
- `g_robot_debug.control.straight_speed_error_cps`
- `g_robot_debug.encoder.left_speed_cps`
- `g_robot_debug.encoder.right_speed_cps`
- `g_robot_debug.encoder.average_speed_cps`
- `g_robot_debug.finish_detected`

先把 `ROBOT_STRAIGHT_TARGET_SPEED_CPS` 调低，能稳定直行后再加速。直行同步参数在 `Core/Src/balance_controller.c` 的 `BalanceController_DefaultConfig()` 中：

- `straight_position_kp`：用于消除左右轮累计路程差。车越跑越偏就适当加；左右来回摆动就减。
- `straight_speed_kd`：用于抑制左右轮瞬时速度差。刚起步或地面阻力变化时跑偏就加；电机输出抖动就减。

判断方向是否正确：如果 `straight_position_error_counts` 为正，说明左轮累计比右轮多，正常情况下 `turn_cmd` 应为负，使左轮输出减小、右轮输出增大。如果方向相反，优先检查 `WHEEL_ENCODER_LEFT_SIGN` / `WHEEL_ENCODER_RIGHT_SIGN`，不要先乱调增益。

## 10. 调 B 点停车和平衡

代码只用灰度传感器检测黑圆：`gray_active_count >= ROBOT_FINISH_ACTIVE_COUNT`，并叠加最小时间和最小编码器距离防止刚出发误判。到 B 点后状态会进入：

```text
ROBOT_STATE_FINISHED_BALANCE
```

如果还没到 B 点就误停，增大 `ROBOT_FINISH_IGNORE_MS`、`ROBOT_FINISH_MIN_POSITION_COUNTS` 或 `ROBOT_FINISH_ACTIVE_COUNT`。如果过了 B 点不停，降低 `ROBOT_FINISH_ACTIVE_COUNT`，并确认黑圆经过时 `gray_active_count` 能达到阈值。

## 11. 最终上场顺序

1. 架空检查角度、电机、编码器、灰度。
2. 落地只测原地平衡，目标 10 秒以上。
3. 低速测编码器直行同步，不追求速度。
4. 调 B 点检测和停车后平衡。
5. 最后再逐步提高 `ROBOT_STRAIGHT_TARGET_SPEED_CPS`，确认全程时间不超过 60 秒。
