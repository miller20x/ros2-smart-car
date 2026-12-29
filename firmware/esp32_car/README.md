# ESP32-S3 智能小车下位机固件

本目录为配套 ROS 2 Humble 智能小车的 ESP32-S3 底层控制固件（基于 ESP-IDF），采用自定义 TCP/UDP 二进制协议与上位机 `ros2_ws/start_conn.py` 通信，与 ROS 1 / ROS 2 版本无关。

## 模块说明

| 目录 | 说明 |
|---|---|
| `main/` | 程序入口 `main.c`、Kconfig 与组件依赖声明 |
| `components/motor/` | 电机 PWM 驱动、编码器测速与 PID 闭环控制 |
| `components/app_mpu6050/` | MPU6050 六轴 IMU 数据采集与姿态解算应用 |
| `components/oled/` | OLED 状态显示屏驱动 |
| `components/protocal/` | 上下位机通信协议打包/解析与 UART DMA |
| `components/wifi/` | WiFi STA/AP 模式、自动重连与 mDNS 设备发现 |
| `components/wireless_conn/` | TCP/UDP 无线透传（底盘与激光雷达数据桥接） |
| `components/lib/` | 底层 I2C、AHRS、DMP、编码器与数学库 |
| `docs/` | YDLIDAR X2 官方数据/开发/使用手册 |

## 烧录前配置 WiFi

打开 `components/wifi/include/wifi.h`，将占位符替换为实际 WiFi / 热点信息：

```c
#define DEFAULT_WIFI_SSID           "YOUR_WIFI_SSID"
#define DEFAULT_WIFI_PASSWORD       "YOUR_WIFI_PASSWORD"
#define DEFAULT_WIFI_AP_PSWD        "YOUR_AP_PASSWORD" // 至少 8 位
```

## 编译与烧录（ESP-IDF）

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p <串口设备> flash monitor
```

烧录启动后，在上位机运行 `ros2_ws/start_conn.py --ip <ESP32_IP> --port 8080` 即可建立虚拟串口桥接。
