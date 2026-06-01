# VS Code CMake Build

This CubeMX project was generated as an IAR EWARM project, so it did not originally contain `CMakeLists.txt`. VS Code's `CMake: Configure/Generate` command needs CMake project files, which are now added.

## Use In VS Code

1. Install these VS Code extensions:
   - CMake Tools
   - Cortex-Debug, only needed for VS Code debugging
2. Open this repository folder in VS Code.
3. Run `CMake: Select Configure Preset`.
4. Select `STM32 Debug`.
5. Run `CMake: Configure`.
6. Run `CMake: Build`.

Output files are generated in:

- `build/Debug/Pendulum.elf`
- `build/Debug/Pendulum.hex`
- `build/Debug/Pendulum.bin`

## Flash And Debug

Do not open or run `Pendulum.elf` directly on Windows. It is ARM firmware for the STM32, not a Windows executable.

CMSIS-DAP/OpenOCD download is available through CMake:

```powershell
cmake --build --preset flash-dap
```

See `Docs/CMSIS_DAP_Download.md` for the 正点原子无线下载器 wiring and troubleshooting notes.

If you use VS Code tasks/debug configurations, use one of these commands instead:

- `Tasks: Run Task` -> `STM32: DAP 下载`
- `Tasks: Run Task` -> `STM32: DAP 复位`
- `Run and Debug` -> `Debug STM32 with ST-LINK`

The debug configuration requires the Cortex-Debug extension.

## Why The Previous Command Failed

The folder had no `CMakeLists.txt`, so it was not a CMake project. The message `terminal process failed to launch, exit code -1` also means VS Code could not start its integrated terminal. If it still appears after these files are added, fix VS Code terminal settings:

1. Open VS Code settings JSON.
2. Remove invalid values under:
   - `terminal.integrated.defaultProfile.windows`
   - `terminal.integrated.profiles.windows`
   - `terminal.integrated.shell.windows`
3. Set the default terminal to `PowerShell` or `Command Prompt`.
4. Restart VS Code.
