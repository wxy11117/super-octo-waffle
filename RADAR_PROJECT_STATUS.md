# 简易雷达项目阶段留档

留档时间：2026-08-16 22:40（Asia/Shanghai）

## 当前结论

项目已完成“无舵机固定方向测距显示”阶段。ESP32-S3 上电后可自动启动，不需要重新烧录；US-100 持续测距，ILI9341 液晶显示固定 90° 方向的雷达画面。

## 已确认硬件

- ESP32-S3-WROOM-1-N16R8：16 MB Flash、8 MB PSRAM。
- 超声波模块：US-100/Y401，当前硬件处于 UART 模式，不使用 HC-SR04 脉冲模式。
- 液晶：2.4 英寸、240x320、SPI、ILI9341 控制器。
- SG90 舵机：当前未接入、未启用。

## 当前接线与通信

### US-100

- 模块 `Trig/Tx` 接 ESP32 GPIO17（ESP32 UART TX）。
- 模块 `Echo/Rx` 接 ESP32 GPIO16（ESP32 UART RX）。
- 串口参数：9600 baud、8N1。
- 测距命令：发送 `0x55`，接收两个字节，结果单位为毫米。

### ILI9341 TFT

- CS：GPIO1
- DC/RS：GPIO2
- RST：GPIO42
- MOSI/SDI：GPIO41
- SCK：GPIO40
- 当前程序不使用屏幕 MISO、触摸和SD卡。

### 调试端口

- 当前 Windows 端口：COM11，监视波特率 115200。
- 最初为 COM10；进入下载模式后Windows重新枚举为COM11，以后端口仍可能随USB环境变化。

## 当前软件入口

- 主程序：`main/fixed_radar_test.c`
- 雷达绘图：`main/radar_lcd.c`
- 组件入口：`main/CMakeLists.txt`
- ILI9341依赖：`main/idf_component.yml`
- PlatformIO配置：`platformio.ini`
- Flash配置：`sdkconfig`、`sdkconfig.defaults`，已设为16 MB。

主程序每约700 ms读取一次US-100，在固定90°方向更新液晶。没有舵机动作。

## 已验证结果

- 固件编译成功并通过写入哈希校验。
- 芯片识别正常：ESP32-S3 rev 0.2、16 MB Flash、8 MB PSRAM。
- US-100 UART模式已实际得到8.5 cm、37.2～39.3 cm和10.9 cm等有效读数。
- 液晶已实际显示雷达网格、固定扫描线和目标点。
- 根据照片发现RGB565字节序错误，已从小端修正为大端并重新烧录；修正后的最终配色应为黑底、绿色网格/扫描线、红色目标点，后续首次继续时应目视复核。
- 拔掉再接上USB电源后，程序应从Flash自动运行；正常启动不要按BOOT，异常时只短按RST。

## 构建环境说明

本机使用PlatformIO和ESP-IDF框架。由于原项目中文路径会触发Windows/Python编码问题，烧录时使用ASCII临时构建目录：

`C:\temp\radar_flash_com10_20260816`

正式源码仍位于本项目目录。修改正式源码后，需要同步本次构建所需文件到上述临时目录再编译。

PlatformIO可执行文件：

`C:\Users\Lenovo\AppData\Roaming\Python\Python312\Scripts\pio.exe`

## 下一阶段

1. 先确认颜色修正后的液晶照片。
2. 接入SG90，信号脚计划使用GPIO18。
3. SG90使用独立、稳定的5 V电源，电源地与ESP32共地，不从ESP32的3.3 V脚供电。
4. 把固定90°显示改成0°～180°往返扫描，并把实时舵机角度传给雷达画面。
5. 完成距离滤波、扫描速度和机械角度校准。
