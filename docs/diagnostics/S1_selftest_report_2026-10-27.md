# 轮足机器人 S1 轮毂驱动自检报告

日期：2026-10-27  
主控模式：S1 黄色指示灯模式  
串口：COM24，USB-SERIAL CH340K  
串口参数：115200，8 数据位，1 停止位，无校验，无流控  
复位方式：S1 复位，通过 RTS 触发  
测试状态：机器人上架，四轮离地

## 一、故障现象

1. 同一只已确认正常的轮毂电机：
   - 连接 M1 时运行平滑；
   - 连接 M0 时，正反方向均出现约 300 ms 一次周期性顿挫。

2. 左右轮驱动通道交叉测试后，故障跟随 M0/B 驱动通道，不跟随电机本体。

3. 断电检查：
   - M0 霍尔线与电源线端点均导通；
   - 未发现持续短路；
   - 插头已重新插紧。

4. 根据厂家指导，将两侧轮毂三相线由：

   `蓝 黄 绿`

   改为：

   `绿 黄 蓝`

5. 改线后，两路均从 `CCW / 3.14` 变为 `CW / 5.24`。

## 二、当前异常

连续两次独立复位 S1，结果完全一致：

- 第 1 路：`sensor_direction==CW`，`PP check: OK!`
- 第 2 路：`sensor_direction==CW`，但 `PP check: fail - estimated pp: 12.00`

异常点：

```text
sensor_direction==CW
PP check: fail - estimated pp: 12.00
Zero elec. angle: 5.24
```

第二路仍在 `PP check` 失败后继续打印 `MOT: Ready`，但连续两次复位均可稳定复现，属于未完全通过的异常状态。

## 三、第一次独立复位原始日志

```text
ets Jul 29 2019 12:21:46

rst:0x1 (POWERON_RESET),boot:0x12 (SPI_FAST_FLASH_BOOT)
configsip: 0, SPIWP:0xee
clk_drv:0x00,q_drv:0x00,d_drv:0x00,cs0_drv:0x00,hd_drv:0x00,wp_drv:0x00
mode:DIO, clock div:1
load:0x3fff0030,len:1420
ho 0 tail 12 room 4
load:0x40078000,len:13540
load:0x40080400,len:3604
entry 0x400805f0
MOT: Monitor enabled!
MOT: Monitor enabled!
MOT: Init
AeroFusion: Enable driver.
MOT: Align sensor.
MOT: sensor_direction==CW
MOT: PP check: OK!
MOT: Zero elec. angle: 5.24
......
MOT: Ready.
MOT: Init
AeroFusion: Enable driver.
MOT: Align sensor.
MOT: sensor_direction==CW
MOT: PP check: fail - estimated pp: 12.00
MOT: Zero elec. angle: 5.24
......
MOT: Ready.
Motor ready.
Set the target velocity using serial terminal:
```

## 四、第二次独立复位原始日志

```text
ets Jul 29 2019 12:21:46

rst:0x1 (POWERON_RESET),boot:0x12 (SPI_FAST_FLASH_BOOT)
configsip: 0, SPIWP:0xee
clk_drv:0x00,q_drv:0x00,d_drv:0x00,cs0_drv:0x00,hd_drv:0x00,wp_drv:0x00
mode:DIO, clock div:1
load:0x3fff0030,len:1420
ho 0 tail 12 room 4
load:0x40078000,len:13540
load:0x40080400,len:3604
entry 0x400805f0
MOT: Monitor enabled!
MOT: Monitor enabled!
MOT: Init
AeroFusion: Enable driver.
MOT: Align sensor.
MOT: sensor_direction==CW
MOT: PP check: OK!
MOT: Zero elec. angle: 5.24
......
MOT: Ready.
MOT: Init
AeroFusion: Enable driver.
MOT: Align sensor.
MOT: sensor_direction==CW
MOT: PP check: fail - estimated pp: 12.00
MOT: Zero elec. angle: 5.24
......
MOT: Ready.
Motor ready.
Set the target velocity using serial terminal:
```

## 五、请客服确认的问题

1. 当前两路均为 `CW / 5.24`，说明相线方向修改正确；为什么第 2 路仍稳定出现 `PP check: fail - estimated pp: 12.00`？

2. 固件预期的极对数和 `PP check` 通过条件分别是多少？

3. `estimated pp: 12.00` 更可能是以下哪一项导致：
   - 霍尔 A/B 信号间歇丢脉冲；
   - 霍尔线序或插头接触异常；
   - 电机实际极对数与固件配置不一致；
   - 电机型号不一致；
   - 对应驱动通道仍有问题？

4. 目前第 2 路仍在 `PP check` 失败后显示 `MOT: Ready`，是否可以继续带载测试？

5. 建议下一步：
   - 继续检查霍尔线；
   - 更换轮毂电机；
   - 更换 M0/B 驱动板；
   - 或更换整块主控板？

## 六、原始日志文件

- `S1_selftest_recheck_1_2026-10-27.txt`
- `S1_selftest_recheck_2_2026-10-27.txt`
