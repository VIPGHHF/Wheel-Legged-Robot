# S1 串口诊断工具

`wheel_leg_serial.py` 是一个只读串口工具，用于采集 StackForce S1 启动和轮毂 FOC 自检日志，并输出结构化摘要。

## 功能

- 列出当前可用串口及其 VID/PID/描述；
- 以指定波特率采集串口原始日志；
- 可选毫秒级时间戳；
- 识别 FOC 对齐、传感器方向、极对数检查、零点标定和失败事件；
- 对已有日志生成文本或 JSON 摘要；
- 采集过程中实时显示识别结果。

## 使用

```bash
python -m pip install -r requirements.txt

python wheel_leg_serial.py ports
python wheel_leg_serial.py capture --port COM24 --baud 115200 --output s1_selftest.log
python wheel_leg_serial.py analyze s1_selftest.log
python wheel_leg_serial.py analyze s1_selftest.log --json-summary s1_selftest.summary.json
```

`--timestamp` 会改变保存的每行内容，适合长时间采集；需要保留固件逐字输出时不要开启。

工具不会写入串口，因此不会触发电机动作。但打开串口可能复位部分 ESP32 开发板，采集前仍需确保机器人处于安全姿态。

