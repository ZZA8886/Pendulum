# 正点原子无线下载器 CMSIS-DAP 下载说明

本工程已配置为使用项目内 OpenOCD，通过 CMSIS-DAP/SWD 给 STM32F407ZGT6 下载代码。

## 硬件连接

将正点原子无线下载器切到 DAP/CMSIS-DAP 模式，并连接到目标板 SWD：

| DAP 下载器 | STM32F407ZGT6 |
| --- | --- |
| SWDIO | PA13 / SWDIO |
| SWCLK | PA14 / SWCLK |
| GND | GND |
| 3.3V / VTref | 目标板 3.3V 参考电压 |
| NRST | NRST，可选但建议连接 |

注意：

- 目标板需要供电，`BOOT0 = 0`。
- DAP 的 `3.3V / VTref` 通常用于识别目标板电平，不一定负责给目标板供电。
- 如果无线下载器和目标板分别供电，二者必须共地。

## 下载命令

首次配置：

```powershell
cmake --preset stm32-debug
```

编译：

```powershell
cmake --build --preset stm32-debug
```

编译并通过 DAP 下载：

```powershell
cmake --build --preset flash-dap
```

只复位目标板：

```powershell
cmake --build --preset reset-dap
```

也可以直接调用目标：

```powershell
cmake --build build/Debug --target flash_dap --parallel
```

如果 PowerShell 提示 `cmake` 无法识别，可以使用 CLion 自带的 CMake：

```powershell
& "D:\C++\CLion 2025.1\bin\cmake\win\x64\bin\cmake.exe" --build --preset flash-dap
```

## 当前 OpenOCD 参数

配置位于 `CMakeLists.txt`：

- OpenOCD：`.tools/openocd/xpack-openocd-0.12.0-7/bin/openocd.exe`
- 接口配置：`interface/cmsis-dap.cfg`
- 目标芯片配置：`target/stm32f4x.cfg`
- 传输：`swd`
- 默认 SWD 速度：`500 kHz`

如果连接不稳定，先降速后重新配置：

```powershell
cmake --preset stm32-debug -DOPENOCD_ADAPTER_SPEED=100
cmake --build --preset flash-dap
```

如果电脑同时插了多个 CMSIS-DAP，可指定序列号：

```powershell
cmake --preset stm32-debug -DOPENOCD_ADAPTER_SERIAL=你的DAP序列号
cmake --build --preset flash-dap
```

## 常见问题

- `unable to find a matching CMSIS-DAP device`：检查下载器是否处于 DAP 模式、USB 是否识别、无线链路是否已连接。
- `target voltage may be too low`：检查目标板供电和 VTref/3.3V。
- `Error connecting DP` 或 `cannot read IDR`：检查 SWDIO/SWCLK/GND，尝试连接 NRST，并把 `OPENOCD_ADAPTER_SPEED` 降到 `100`。
- 下载成功但程序不运行：确认 `BOOT0 = 0`，并检查复位脚或外设供电。
