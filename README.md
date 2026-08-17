# 简易超声波雷达模块

基于 ESP32-S3、US-100 超声波测距模块和 ILI9341 SPI 液晶制作的简易雷达演示项目。

> 这是通过超声波飞行时间测距实现的“雷达式”可视化装置，不是射频多普勒雷达。

## 当前功能

- US-100 使用 UART 模式持续测距。
- ILI9341 液晶显示雷达网格、扫描线、距离和目标点。
- 当前为无舵机固定 90° 方向显示。
- 固件写入 ESP32-S3 后，上电即可自动运行。

## 硬件

- ESP32-S3-WROOM-1-N16R8（16 MB Flash、8 MB PSRAM）
- US-100/Y401 超声波测距模块
- 2.4 英寸 240×320 SPI TFT（ILI9341）
- SG90 舵机（计划下一阶段接入，当前未启用）

## 接线

### US-100（UART 模式）

| US-100 | ESP32-S3 |
| --- | --- |
| Trig/Tx | GPIO17（UART TX） |
| Echo/Rx | GPIO16（UART RX） |
| GND | GND |
| VCC | 模块要求的电源输入 |

串口参数为 9600 baud、8N1。主控发送 `0x55`，模块返回两个字节的毫米距离值。

### ILI9341 TFT

| TFT | ESP32-S3 |
| --- | --- |
| CS | GPIO1 |
| DC/RS | GPIO2 |
| RST | GPIO42 |
| MOSI/SDI | GPIO41 |
| SCK | GPIO40 |

当前程序不使用屏幕 MISO、触摸和 SD 卡接口。

## 软件入口

- `main/fixed_radar_test.c`：当前主程序与 US-100 UART 测距。
- `main/radar_lcd.c`：ILI9341 初始化和雷达画面绘制。
- `main/CMakeLists.txt`：当前 ESP-IDF 组件入口。
- `platformio.ini`：PlatformIO 配置。

## 构建

项目使用 PlatformIO + ESP-IDF。连接开发板后执行：

```powershell
pio run
pio run --target upload
pio device monitor --baud 115200
```

如果 Windows 下中文项目路径导致 Python/PlatformIO 编码异常，可复制源码到纯英文临时路径后构建。串口号可能随 USB 重新枚举发生变化，请以设备管理器中的实际端口为准。

## 已验证状态

- ESP32-S3、16 MB Flash 和 8 MB PSRAM 识别正常。
- US-100 UART 模式已取得多组有效距离数据。
- ILI9341 已显示固定方向雷达界面。
- 当前固件断电重连后可从 Flash 自动启动。

更完整的阶段记录见 [RADAR_PROJECT_STATUS.md](RADAR_PROJECT_STATUS.md)。

## 下一阶段

1. 复核 RGB565 字节序修正后的最终配色。
2. 使用 GPIO18 接入 SG90 控制信号。
3. 舵机使用独立稳定的 5 V 电源，并与 ESP32 共地。
4. 实现 0°～180°往返扫描、滤波和机械角度校准。
