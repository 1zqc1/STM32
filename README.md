# STM32C532 双轮台架固件

基于 STM32C532CCT6 的 M1/M2 双轮台架工程。通过 USART2 发送命令，可测试正反转、停机和编码器输入。本版本已实测持续正转、持续反转、反向点动后自动停止以及串口手动停机。

## 工程文件

- [test1.ioc2](test1.ioc2) 是 STM32CubeMX2 配置。
- [test1_cmake](test1_cmake/) 是可直接编译的 CMake 工程，包含生成代码、CMSIS、STM32C5 驱动和 VS Code 配置。
- [motor_bench.c](test1_cmake/motor_bench.c) 处理 PWM、引脚和串口回包。[motor_bench_control.c](test1_cmake/motor_bench_control.c) 处理命令和电机状态。[回归测试](test1_cmake/tests/motor_bench_control_test.c) 覆盖点动、持续转动、串口回包和停机条件。

## 编译和烧录

准备 CMake 3.30 或更新版本、Ninja 和 Arm GNU Toolchain，并将工具加入 PATH。以下命令在仓库根目录执行。

```sh
cd test1_cmake
cmake --preset debug_GCC_STM32C532CCT6
cmake --build --preset debug_GCC_STM32C532CCT6 --target test1
```

编译产物为 `build/debug_GCC_STM32C532CCT6/test1.elf`。

Windows 上也可以在 VS Code 打开 `test1_cmake`，安装 STM32CubeIDE 相关扩展，确保 PowerShell 7 的 `pwsh.exe` 在 PATH 中，然后运行 **Tasks: Run Task → STM32C532 Flash and Run**。按提示输入 ST-LINK 序列号和 STM32CubeProgrammer CLI 可执行文件的完整路径。烧录任务会先编译，再校验写入结果并复位。烧录时关闭电机驱动板的 12 V 供电，保留 MCU 的 USB 连接。

## 信号接线

| STM32 引脚 | 用途 |
| --- | --- |
| PA8 | TIM1_CH1 PWM，20 kHz，台架占空比 12% |
| PB0、PB1 | M1 两路方向控制信号 |
| PA0、PA1 | TIM2 编码器 A、B 相输入 |
| PA5、PA7、PB15 | M2 PWM、INA、INB |
| PB10、PB13 | M2 TIM8 编码器 A、B 相，经 3.3 V 电平转换 |
| PA2、PA3 | USART2 TX、RX |
| GND | STM32 与驱动板的信号地 |

电机由驱动板的 12 V 电源供电。使用编码器时，先确认 A、B 相电平与 STM32 输入兼容。

## 串口用法

在 VS Code 串口终端选择板载 ST-LINK 虚拟串口，设置 **115200、8N1、无流控**。普通命令使用 CR 或 LF 结束，输入时按一次 Enter 即可。命令使用小写，前后不加空格。

| 指令 | 动作或回包 |
| --- | --- |
| `arm` | 返回 `ARMED` 后，在 5 秒内提交一次运动指令 |
| `f` / `r` | 正向 / 反向点动 200 ms，随后自动回 `STOP` |
| `run f` / `run r` | 持续正转 / 反转，返回 `RUN F` / `RUN R` |
| `s` | 停机并解除解锁，返回 `STOP` |
| `!` | 固件收到该字符即停机，支持逐字发送的终端无需按 Enter |
| `status` 或空回车 | 查看状态和剩余等待时间 |
| `m1` / `m2` / `both` | 选择驱动目标，上电默认 M1 |
| `e` | 同时返回 ENC M1=… M2=… 累计计数 |
| `m` | 停机时切换编码器监视。监视开启时禁止启动 |
| `?` | 查看命令帮助 |

台架测试时先架空车轮。换向时先发 `s`，观察车轮停稳，再发 `arm` 和新的方向命令。`WAIT stop_ms=… encoder_ms=…` 对应停机间隔和编码器计数稳定时间，分别要求 1 s 和 300 ms。两项归零后重新发 `arm`。如果持续运行中串口失去响应，切断驱动板的 12 V 电源。

## 主机回归测试

在 `test1_cmake` 中，可用主机 C 编译器测试状态机逻辑。Windows 将输出文件名写成 `motor_bench_test.exe`。

```sh
cc -std=c11 -Wall -Wextra -Werror -I . motor_bench_control.c tests/motor_bench_control_test.c -o motor_bench_test
./motor_bench_test
```

第三方组件的许可见其目录中的 `LICENSE.md`。
