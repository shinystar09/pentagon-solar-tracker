# 五边形双轴追光器

Dual-axis Arduino solar tracker using a pentagonal array of five light sensors.

将五路光敏传感器的读数合成为方向向量，驱动水平和俯仰两个舵机。

## 使用方法

使用 Arduino IDE 打开 `pentagon-solar-tracker.ino`，安装 Servo 库。按草图开头的接线图准备硬件，选择开发板并编译。串口监视器设为 115200 波特。

| 接口 | 用途 |
|---|---|
| A0–A4 | 五个光敏分压输入，按 72° 间隔排列 |
| D9、D10 | 水平和俯仰舵机信号 |
| D13 | 状态灯 |

启动时先静态采样 2 秒，再扫描 5 秒。追踪模式之外还包含阴云暂持和夜间休眠。机械行程和光照阈值需根据实物校准。本仓库未做实机验证。

## 编译验证

Arduino Uno · Arduino AVR Boards 1.8.8 · Servo 1.3.0

在仓库根目录运行 `arduino-cli compile --fqbn arduino:avr:uno .`。已验证编译，未验证实际舵机和传感器。

## License

[MIT](LICENSE) · shinystar09
