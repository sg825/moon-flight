# moon-flight 修复与验证说明

基于 [position 分支的 ca33d60](https://github.com/sg825/moon-flight/tree/ca33d605e29a0e89f48e664532efd0b9c0ffd39c)。适用于这份飞控源码。不要将增量补丁直接套到仅有闪灯示例的 main 上。

**这是一版待拆桨台架验证的固件。** 尚未确认实物芯片、板卡接线、实际接收机失联输出及电机方向。未连接飞控、烧录或试飞。测试报告中的停机表示软件输出停机命令，未测量电机转速。

## 保护策略和操作变化

- 以 WorkBench 和 Keil 工程的 AT32F435RGT7 为当前假设，统一工程和链接配置。采用 1024 KiB Flash、384 KiB SRAM，GCC 主栈为 2 KiB，栈顶按 8 字节对齐。[雅特力数据手册](https://www.arterychip.com/download/DS/DS_AT32F435_437_V2.12_EN.pdf#page=14) 给出了料号及存储配置。烧录前须核对芯片丝印、存储分配、引脚、时钟和程序起始地址 0x08000000。
- 上电静置，等待 IMU 完成 200 次采样校准。接收机、IMU、DShot 初始化或控制线程创建失败时禁止启动控制。定位设备失效允许 ACRO 和 ANGLE 工作。
- CH5 必须先低于 −500 再高于 500，解锁时归一化油门不高于 2.5%，CH7 不得在 HOLD 高位。高油门请求被拒后，降油门不会自动启动。**原有解锁后最低基准油门 15% 仍在，解锁即可能转动电机。** 角速度 PID 写入和 IMU 校准只允许在锁定时执行。移除绕过保护的直接解锁、电机输出调试入口。
- 接收端按长度和 CRC 解析，整帧发布。正常每 2 ms 轮询，间隔达到 12 ms 时丢弃可能积压的字节。最后有效帧过去 500 ms、串口读出错或收到锁定指令时，控制端清零四路输出，重连须重新拨动 CH5。接收机若在真实射频失联后持续发送合法的预设或保持通道值，单凭帧时间无法识别，务必另测。
- **当前采用直接停机策略，空中触发会失去动力。** 单次采集或姿态解算失败、非有限控制输入、丢拍、相邻唤醒间隔达到两个 8 kHz 周期或等待定时器约 5 ms 超时，也会锁定并发送停机命令。没有自动降落、返航、空地识别或独立硬件看门狗保护流程。线程或 MCU 完全停滞时无法保证发出停机命令。
- CH7 低位为 ACRO，中位为 ANGLE，高位请求 HOLD。只有导航和绝对航向均有效时，才锁存北、东、高度目标。六轴 IMU 只能提供相对偏航，默认的 flight_heading_deg() 返回不可用，解锁后请求 HOLD 将回退到 ANGLE。失效恢复后须重新选择模式。位置增益初值 1°/m，每个水平轴限幅 5°，仅经模拟航向测试，未实机整定。

## 分阶段修复和检查

| 阶段 | 主要更改 | 验证方式 |
| --- | --- | --- |
| 构建和板级 | 补齐函数原型、大小写路径及启动检查，统一目标，修复仅接收 DMA 的空指针和环形缓冲区回绕 | GCC 编译、链接、向量和符号检查，UART 模拟中断 |
| 遥控和控制 | 处理帧内 0xC8、半帧、粘包和积压，增加解锁互锁、失联停机、有限数检查及 PID 抗饱和 | 遍历 CH1 的 1640 帧，重放高位启动、断流、499 ms 延迟取旧帧、重连及四路混控 |
| IMU 和调度 | 修正零轴积分、校准样本和零偏，限制 SPI DMA 等待，检测延迟并合并积压唤醒，改用错误计数器 | 模拟故障、时钟回绕、线程唤醒及 DMA 中断缺失。IMU 套件在 MSVC /Od 和 /O2 下各执行一次 |
| 导航和 HOLD | 检查 UBX 长度、双校验、新鲜度和定位质量，修正字段和预测更新，气压独立融合，锁存目标、修复高度正负号并按航向转换水平修正 | 畸形帧、零 DOP、重复和过期数据、非有限值、气压异常和失效退出。低于目标 0.1 m 时补偿 +0.1，高于时 −0.1 |
| 遥测和地面站 | 恢复 ANO 二进制发送，支持文本混发，修正帧边界、定位状态、精度单位和 PID 小数位 | 6 类固件编码帧到 Python 的字节回环、协议单测和离线 Tk 界面启动 |
| SD 卡和黑盒 | 隔离复用引脚，禁止自动格式化，创建新文件避免覆盖，短写时保留未写完的部分，处理同步失败 | 独立 SD 配置编译，模拟无文件系统、重名、部分写入、同步失败和关闭重试 |

## 接口与配置限制

- UART1 按 420000 波特率接收 ELRS/CRSF。UART2 要求 GPS 已按 115200、8N1 发送标准 92 字节 UBX NAV-PVT 载荷，间隔小于 500 ms。已去掉未经实物验证的 GPS 初始化命令。若模块只发 NMEA 或是 1 Hz 输出，导航无法持续就绪。
- UART3 为 115200，默认发送 ANO。更新后的地面站支持 0xF4 的四位小数增益和旧 0xF1 帧。控制台与遥测共用串口，板上仍需检查并发打印对帧完整性的影响。
- SDIO2 与 UART2 共用 PA2、PA3，与 LED 共用 PC2。飞控配置禁用 SD 卡初始化。MOON_SD_BENCH=1 是独立的存储测试配置，关闭控制、GPS 和 LED。两种配置均不开放原始扇区写入测试。尚未实现 GPS 与 SD 黑盒同时工作，需结合实物重新分配引脚。

## Windows 复测

用 Python 3.12、SCons 4.11.1、Arm GNU Toolchain 14.3.1 以及 Visual Studio 2022 C++ Build Tools。将 arm-none-eabi-gcc 和同目录的工具加入 PATH，在工程根目录运行。若已设置外部 RTT_ROOT，请先清除以使用随工程提供的 RT-Thread。

~~~powershell
python -m pip install scons==4.11.1
$env:RTT_EXEC_PATH = Split-Path -Parent (Get-Command arm-none-eabi-gcc).Source
$env:RTT_CC = "gcc"
$env:MOON_BUILD = "release"
$env:MOON_TELEMETRY = "ano"
$env:MOON_SD_BENCH = "0"
scons -j8
python tests/verify_elf.py
.\tests\run_all.bat
~~~

MOON_BUILD 缺省为 debug（-O0），release 使用 -O2。MOON_TELEMETRY 支持 ano、mixed 和 text。SD 专用配置的镜像检查命令为 `python tests/verify_elf.py --sd-bench`。验证包只提供 release、ano、MOON_SD_BENCH=0 的固件。默认调试优化等级和交付固件不同。

8 套主机测试使用真实源码或提取的函数及模拟平台。IMU 初始化失败等故障注入会产生预期错误提示，以退出码和最后的 PASS 为准。可选 GUI 测试需要含 Tk 的 Python 及 pyserial、numpy、matplotlib，单独执行 `python tests/ground_station/gui_smoke.py`。未对 Keil 和 IAR 交叉构建进行验证。

## 拆桨台架验收

1. 隔离推进系统，核对板型、引脚、启动日志、校准、通道顺序、姿态轴与符号。使用逻辑分析仪检查四路 DShot 帧顺序及锁定时的停机命令。
2. 检查上电开关已高、油门过高、正常拨动、接收机断流、真实遥控器关闭、重连和重新解锁。核实接收机在射频丢失时实际发什么帧。
3. 在遥测满负载和传感器异常下查看 fc_status。记录 max_cycles、missed、late、rejected、timer_timeouts、uart_overflows 及 spi_errors。max_cycles 只覆盖线程内处理段，必须配合外部测量确认 125 微秒周期和抖动。未验证实际能稳定达到 8 kHz 采样和 4 kHz 控制。
4. 对照真实 GPS 数据和气压变化验证定位失效与恢复。SD 测试使用单独固件和专用测试卡。确定实机失联处置方案、绝对航向来源、控制增益和硬件时序后，再做后续飞行评估。
