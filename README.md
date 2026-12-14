# EbikeTerminal

基于 GNSS 与 IMU 的电动自行车异常移动定位报警终端 —— 下位机固件（STM32F103C8T6）。

停好车后按下布防键，终端先用 IMU 判断车身是否被移动，再用 GNSS 位移确认是否真的被推走：短时碰触不会报警，持续推行才会触发蜂鸣器；定位无效时只提示"IMU 检出的疑似移动"，不会误报。

## 功能

- **GNSS 定位**：ATGM336H 模块，NMEA 0183 解析（GGA / RMC / GSA），三维定位且 HDOP ≤ 2.0 才判为有效
- **IMU 判定**：MPU6050 以 100 Hz 采样，幅度与持续时间联合判定，区分"疑似移动"与"短时碰触"
- **位移确认**：布防时用 10 次有效定位求均值建立停车参考点，观察时段内连续 3 次超过位移门限即报警
- **定位降级**：定位无效时不触发位移报警，OLED 标明定位状态
- **人机交互**：0.96" OLED 显示状态、定位、经纬度、位移与门限；两个按键（布防/撤防、消音）；有源蜂鸣器与报警指示灯
- **调试串口**：115200 8N1，输出全部事件与时刻，便于记录测试数据
- **预留上报接口**：`Firmware/APP/uplink.c` 提供 4G / MQTT 报文打包函数，本版不含传输实现

## 硬件

| 器件 | 型号 | 接口 |
|---|---|---|
| 主控 | STM32F103C8T6（64 KB Flash / 20 KB RAM，72 MHz） | — |
| 定位模块 | ATGM336H-5N（北斗/GPS，陶瓷天线） | UART 9600 8N1 |
| 惯导模块 | GY-521（MPU6050） | I²C，地址 0x68 |
| 显示屏 | 0.96" OLED（SSD1306，128×64） | I²C，地址 0x3C |
| 蜂鸣器 | 有源蜂鸣器模块（高电平触发） | GPIO |
| 按键 | 轻触按键 ×2 | GPIO |
| 供电 | 5V USB 移动电源 | — |

## 接线

| 功能 | 模块引脚 | STM32 引脚 |
|---|---|---|
| GNSS 发送 | ATGM336H TX | PA10（USART1_RX） |
| GNSS 接收 | ATGM336H RX | PA9（USART1_TX，预留配置指令） |
| IMU 时钟 | GY-521 SCL | PB6（I2C1_SCL） |
| IMU 数据 | GY-521 SDA | PB7（I2C1_SDA） |
| OLED 时钟 | OLED SCL | PB10（I2C2_SCL） |
| OLED 数据 | OLED SDA | PB11（I2C2_SDA） |
| 布防/撤防键 | KEY1 | PB12（内部上拉，按下接 GND） |
| 消音键 | KEY2 | PB13（内部上拉，按下接 GND） |
| 蜂鸣器 | IN | PB14（推挽输出） |
| 报警指示灯 | — | PB15（推挽输出） |
| 调试串口 | CH340 RXD ← STM32 TX | PA2（USART2_TX） |
| 调试串口 | CH340 TXD → STM32 RX | PA3（USART2_RX） |

- 两路 I²C 各需 4.7 kΩ 上拉电阻；IMU 与 OLED 分用 I2C1 与 I2C2，避免地址冲突。
- PA13 / PA14 留作 SWD 调试，PB2 留作 BOOT1。
- 所有引脚与外设定义集中在 `Firmware/USER/board.h`，改板只需修改这一个文件。

## 工作原理

状态机：`IDLE 撤防 → ARMED 布防 → SUSPECT 疑似 → ALARM 报警`

1. **布防**：静置 3 s 采集 IMU 基线（期间方差超限会重新采集），同时用 10 次有效定位求均值建立停车参考点。
2. **疑似移动**：相对基线的加速度变化 > 40 mg 或角速度变化 > 15 °/s 且持续 ≥ 0.5 s；峰值 > 150 mg 且持续 < 0.3 s 记为短时碰触。
3. **位移确认**：进入疑似状态后开启 60 s 观察时段，每 2 s 检查一次新定位。同一 UTC 的 GGA 只计一次。相对参考点的水平位移连续 3 次超过门限（初值 8 m）触发报警。窗口结束时若仍持续移动，清零计数并开启下一窗口。
4. **定位无效**：GGA 和 GSA 都需在最近 5 s 内更新，且须有有效坐标、三维定位和 0 < HDOP ≤ 2.0。RMC 只更新速度、航向。定位无效期间暂停位移计数，疑似状态下 OLED 显示定位无效和 IMU 提示。尚未建立停车参考点时只做 IMU 检测。
5. **报警恢复**：报警后连续静止 ≥ 30 s 且位移稳定，重新建立参考点并回到布防状态。IMU 读取失败会打断静止计时，屏幕显示 `IMU FAIL`。IMU 和 OLED 通信失败后各自每秒重试初始化。

报警时延 = 蜂鸣器开始鸣叫的时刻 − IMU 首次检出疑似移动的时刻。

## 编译与烧录

- 工具链：Keil MDK 5（ARM Compiler 5）；STM32F10x 标准外设库 V3.5.0 与 CMSIS 已随工程放在 `Firmware/LIB`
- 打开 `Firmware/EbikeTerminal.uvprojx`，编译后生成 `Firmware/OUTPUT/EbikeTerminal.hex`
- 烧录：SWD（PA13 / PA14）或串口 ISP，调试器在 Options for Target → Debug 中选择
- 资源占用：ARMCC 5.06 update 5 全量编译，Flash 约 18.86 KiB，RAM 约 3.65 KiB

## 使用

- **KEY1**：撤防 ↔ 布防；**KEY2**：报警消音，保留报警灯闪烁和屏幕提示
- **OLED 五行**：状态与卫星数 / 定位状态与 HDOP / 经纬度或提示 / 位移、门限与计数 / IMU 实时量
- **调试串口事件**：`BOOT`、`ARM`、`DISARM`、`BASE_OK`、`REF_OK`、`SUSPECT`、`TOUCH`、`LOC`、`GNSS_INVALID`、`ALARM`、`SILENCE`、`RECOVER`

串口输出示例：

```
[t=00020100ms] ARM  key1
[t=00023500ms] BASE_OK a0=(12,-8,1002)mg w0=(0,0,0)dps
[t=00041200ms] REF_OK lat0=31.230418N lon0=121.473701E n=10
[t=00058100ms] SUSPECT dA=52mg dW=3dps dur=520ms
[t=00060100ms] LOC d=9.8m thr=8.0m cnt=1/3
[t=00064100ms] ALARM MOVE d=10.9m delay=6000ms
```

布防就绪后，串口每 2 s 输出一行带经纬度的 `LOC` 记录，可直接用于静置标定与测试记录。

## 参数标定

门限初值集中在 `Firmware/APP/detect.h`。位移门限按静置数据标定：

1. 在开阔场地布防静置 10 min，记录串口每 2 s 输出的 `LOC` 行（约 300 点）
2. 计算各点相对均值的位移，求标准差 σ 与最大值 d_max
3. 取 `D_thr = max(3σ, d_max) × 1.2`，且不小于 5 m

## 硬件设计

`hardware/` 是配套的转接板设计：核心板与各模块通过排母插接，板上集成 3.3 V 稳压（AMS1117-3.3）、I²C 上拉电阻、按键与电源/报警指示灯。

- KiCad 10 工程：`hardware/EbikeTerminal.kicad_pro`（原理图 `.kicad_sch`、PCB `.kicad_pcb`）
- 制造文件：`hardware/gerber/`（Gerber、钻孔、贴片坐标）与 `hardware/bom.csv`
- 图纸：`hardware/EbikeTerminal-schematic.pdf`、`hardware/EbikeTerminal-pcb.pdf`

## 目录结构

```
Firmware/
  USER/                  main.c、stm32f10x_it.c、board.h（引脚与外设配置）
  APP/                   state.c（状态机）、detect.c（IMU 判定与位移确认）、uplink.c（预留上报打包）
  HARDWARE/              gnss / imu / oled / key / buzzer / debug / i2c 驱动
  LIB/                   STM32F10x 标准外设库与 CMSIS
  tools/gen_font.ps1     OLED 中文字库生成脚本
  tools/test_firmware.py ARM 固件仿真回归测试
  EbikeTerminal.uvprojx  Keil 工程
hardware/                转接板 KiCad 工程、Gerber、BOM 与图纸
```

## 开发注意事项

- 源文件必须保存为**带 BOM 的 UTF-8**：ARMCC 只有在文件带 BOM 时才按 UTF-8 解析中文，否则会报 `invalid multibyte character sequence` 或 `missing closing quote`。
- 修改界面中文后需重新运行 `Firmware/tools/gen_font.ps1` 生成字库，脚本会扫描源码中的字符串自动收集字形。
- I²C 默认 400 kHz；使用面包板或较长杜邦线调试时，可在 `board.h` 中改为 100000。

## 固件回归测试

先在 Keil 中全量编译 `EbikeTerminal` 目标，再从仓库根目录运行以下 PowerShell 命令。测试读取 `Firmware/OUTPUT/EbikeTerminal.axf` 的指令和符号，每次修改 C 代码后都需重新编译。

```powershell
python -m pip install --target Firmware/OUTPUT/testlibs unicorn==2.1.4 pyelftools==0.33
$env:PYTHONPATH = 'Firmware/OUTPUT/testlibs'
python Firmware/tools/test_firmware.py -v
```

测试模拟外设输入，覆盖定位有效性、IMU 采样、报警和恢复、I²C 寄存器操作、OLED 字形与掉线重试。实板联调时还需检查两路 I²C 的应答与时序、GNSS 模块是否输出 GSA、按键消音和实际推行时的报警距离。

## 后续扩展

4G / MQTT 上报不包含在本版固件中。`Firmware/APP/uplink.c` 已按主题 `ebike/{id}/hb`、`loc`、`alarm`、`state`、`ack` 预留报文打包函数，接入 Cat.1 模块（如 Air780E）时可直接调用。
