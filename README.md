# Wheel-Legged Robot

StackForce 大轮足机器人（S1）的 ESP32-S3 固件源码、串口自检工具和轮毂 FOC 故障定位记录。

这个仓库面向三类使用场景：

- 学习轮腿机器人平衡控制、运动学、LQR 与 VMC 的实现；
- 使用 PlatformIO 重新编译或二次开发课程固件；
- 复现轮毂 BLDC/FOC、霍尔传感器和 CAN 关节电机相关故障的排查流程。

## 项目结构

```text
.
├── firmware/
│   ├── sf-bipedal-wheel/        # 当前轮腿机器人固件（T33 候选）
│   └── stackforce-course/       # StackForce 官方课程源码（保持原课程目录）
├── tools/
│   ├── serial_diagnostics/      # 串口日志采集与 FOC 自检结果分析工具
│   └── wheel_telemetry/         # UDP 遥测、LQR 复核和频谱分析工具
├── docs/
│   ├── diagnostics/             # S1 实测日志、判断依据与检查清单
│   └── hardware/                # 主控板、驱动板和霍尔接口资料
└── LICENSE                      # Apache License 2.0
```

## 已包含的固件课程

`firmware/stackforce-course/` 保留了以下 PlatformIO 工程：

- `第四课_关节电机控制`
- `第五课_运动学正逆解`
- `第六课_用PID实现变腿高自稳定平衡`
- `第八课_LQR最优控制原理`
- `第九课_LQR变腿高自稳定实机部署`
- `第十课_VMC`
- `第十一课_VMC实现`

目标 MCU 为 ESP32-S3，框架为 Arduino，串口监视波特率为 `115200`。部分工程依赖随源码提供的 `lib/SF_Motor/libSF_Motor.a`。

## 当前轮腿固件

`firmware/sf-bipedal-wheel/` 是当前实机开发主线，包含：

- SI 单位轮速与位置状态；
- PID 起立后切换四状态 LQR/LQI；
- 接管门限迟滞与在线增益调整；
- CAN 关节反馈、温度和错误位；
- 152 / 155 / 157 字节遥测快照；
- T33 参考通道自适应积分候选。

当前板载硬件验证版本为 T32。T33 已完成编译和协议测试，但尚未完成实机
双地面验收，详情见
[firmware/sf-bipedal-wheel/README.md](firmware/sf-bipedal-wheel/README.md)。

UDP 工具位于 `tools/wheel_telemetry/`。T33 帧格式为：

```python
FMT = "<2sH16fIBBBfI4B4B4BI4f4f4IIBBhh"
```

共 157 字节、52 个业务字段。

配套的遥测、波形、健康评分和 LQR 调试工具：

<https://github.com/VIPGHHF/RobotDebugStation>

## 编译与烧录

安装 [PlatformIO](https://platformio.org/) 后，进入任一课程目录：

```bash
cd firmware/stackforce-course/第十一课_VMC实现
pio run
pio run --target upload
pio device monitor --baud 115200
```

其他课程将目录名替换为对应文件夹即可。烧录前请先确认开发板型号、外设供电和电机驱动使能状态。

仓库整理时已使用 PlatformIO `espressif32@6.6.0` 完成 `第十一课_VMC实现` 的编译验证：Flash 占用约 9.7%，RAM 占用约 6.6%。编译成功只表示源码可以生成固件，不代替实机功能与安全测试。

## 串口诊断工具

工具只读取串口，不向机器人发送运动指令。它能够保存完整启动日志，并识别 SimpleFOC 风格的以下关键事件：

```text
MOT: Align sensor.
MOT: sensor_direction==CW
MOT: PP check: OK!
MOT: Zero elec. angle: 5.24
MOT: Ready.
MOT: Failed to notice movement
MOT: Init FOC failed.
```

安装依赖：

```bash
python -m pip install -r tools/serial_diagnostics/requirements.txt
```

列出串口并开始记录：

```bash
python tools/serial_diagnostics/wheel_leg_serial.py ports
python tools/serial_diagnostics/wheel_leg_serial.py capture --port COM24 --output docs/diagnostics/captures/s1.log
```

分析已经保存的日志：

```bash
python tools/serial_diagnostics/wheel_leg_serial.py analyze S1_selftest_full_raw_2026-10-26.txt
```

退出采集使用 `Ctrl+C`。默认日志保持串口原文；添加 `--timestamp` 可在每行前写入毫秒级时间戳。

## 故障排查记录

- [轮毂电机 FOC `alignSensor()` 诊断清单](docs/diagnostics/轮毂电机FOC_alignSensor诊断清单_2026-11-04.md)
- [逻辑分析仪霍尔线测试步骤](docs/diagnostics/逻辑分析仪_霍尔线测试步骤_2026-10-27.md)
- [S1 轮毂驱动自检报告](docs/diagnostics/S1_selftest_report_2026-10-27.md)
- [诊断资料索引](docs/diagnostics/README.md)

这些记录保存了故障现象、对照实验、原始启动日志和建议检查顺序。它们用于工程复现，不替代厂家针对具体硬件版本给出的维修说明。

## 安全说明

轮腿机器人包含高功率电池、轮毂电机、CAN 关节电机和运动机构。调试时应始终：

1. 架起机器人并使所有轮子离地；
2. 插拔线缆前先断开电池；
3. 只让有资质的人员进行带电测量；
4. 不把逻辑分析仪或控制板地线接到电机功率相线；
5. 首次上电使用限流电源或按厂家流程执行；
6. FOC 自检未完整通过时不要直接落地带载。

## 来源与许可

`firmware/stackforce-course/` 来自 StackForce 大轮足机器人开源课程资料，原项目采用 Apache License 2.0。该部分版权归原作者及原项目贡献者所有，本仓库不主张其所有权。

本仓库新增的串口诊断工具、整理说明和实测记录同样按 Apache License 2.0 发布。再分发修改后的源码时，请保留 `LICENSE`、来源说明和修改记录。

为控制仓库体积并降低无关信息泄露风险，本仓库未包含厂家整片 Flash 镜像、重复的源码压缩包、Pro/E 结构文件和含订单信息的返修单。

