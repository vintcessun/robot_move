# Robot Move — ESP32-S3 Embassy 移植

对应原始 C++ 项目：`D:\RAProject\RobotMov`（Renesas RA + FreeRTOS）  
移植目标平台：ESP32-S3 WROOM-1（Octal PSRAM），Embassy 异步运行时

---

## 引脚定义

### RS-485 舵机总线（UART1 → HiWonder 总线舵机）

| 信号 | GPIO | 对应 C++ 引脚 | 说明 |
|------|------|---------------|------|
| TX   | GPIO17 | UART2 TX | 数据输出 → RS-485 DI |
| DE   | GPIO18 | BSP_IO_PORT_01_PIN_13 | 驱动使能（HIGH=发送，对应 C++ DE） |
| nRE  | GPIO19 | BSP_IO_PORT_01_PIN_12 | 接收使能（LOW=禁止接收，对应 C++ nRE） |

- **波特率**：115200  
- **协议帧**（10 字节）：`0x55 0x55 ID 7 0x01 pos_lo pos_hi dur_lo dur_hi checksum`  
- **校验**：`checksum = ~(ID + 7 + 0x01 + pos_lo + pos_hi + dur_lo + dur_hi)`  
- **RS-485 时序**：DE=HIGH, nRE=LOW → 延时 2ms → 写帧 → flush → DE=LOW, nRE=HIGH

---

### 音频 TTS 模组（UART2）

| 信号 | GPIO | 对应 C++ 引脚 | 说明 |
|------|------|---------------|------|
| TX   | GPIO16 | UART5 TX | 数据输出 → 模组 RX |
| RX   | GPIO15 | UART5 RX | 数据输入 ← 模组 TX |

- **波特率**：9600  
- **发送帧格式**：`0xAA 0x55 0xFF code 0xFB`（对应 C++ `AudioTask::send_cmd(code)`）  
- **接收格式**：`0x55` 前导 + `cmd_byte`（语音识别结果，最多 100ms 超时等待第二字节）

**语音命令映射：**

| 命令字节 | C++ 行为 | Rust 行为 |
|---------|---------|---------|
| 0x01 | `LOG_INFO("Hello tata")` | info 日志 |
| 0x02 | `servo_tasks[11]()` | `SERVO_CH.send(RunAction(11))` |
| 0x03 | `servo_tasks[4]()` | `SERVO_CH.send(RunAction(4))` |
| 0x04 | `faces[19].display()` | stub（无 LCD） |
| 0x05 | `faces[4..12].display()` 循环 | stub（无 LCD） |
| 0x06 | `servo_tasks[8]()` | `SERVO_CH.send(RunAction(8))` |
| 0x07 | `servo_tasks[7]()` | `SERVO_CH.send(RunAction(7))` |

---

### 摄像头模组（UART0）

| 信号 | GPIO | 对应 C++ 引脚 | 说明 |
|------|------|---------------|------|
| TX   | GPIO43 | UART4 TX | 数据输出 → 摄像头 RX |
| RX   | GPIO44 | UART4 RX | 数据输入 ← 摄像头 TX |

- **波特率**：115200  
- **协议**：文本 AT 命令，发送后等待 `OK` 响应

**初始化 AT 命令序列（对应 C++ `CameraModule::connect_wifi()` + `get_ip()`）：**

| AT 命令 | 说明 | 超时 |
|---------|------|------|
| `sta_ssid:HONOR` | 配置摄像头 WiFi SSID | 5000ms |
| `sta_pd:8888888888` | 配置摄像头 WiFi 密码 | 5000ms |
| `wifi_mode:1` | 设置 STA 模式 | 5000ms |
| `sta_ip` | 查询摄像头 IP | 10000ms，响应格式：`sta_ip:X.X.X.X` |
| `ai_mode:<N>` | 设置 AI 模式（0-5） | 2000ms（按需调用） |

获取 IP 后，向 TCP 服务器发送 `{0x04, ip[0], ip[1], ip[2], ip[3]}`（对应 C++ `init_camera(controller)`）。

---

## 网络配置

| 参数 | 值 |
|------|----|
| WiFi SSID | `HONOR` |
| WiFi 密码 | `8888888888` |
| TCP 服务器 IP | `10.26.69.89` |
| TCP 服务器端口 | `9000` |
| 握手消息 | `Hello`（连接后立即发送） |

---

## TCP 命令协议（服务器 → 设备）

| 命令 | 字节数 | 说明 | Rust 处理 |
|------|--------|------|---------|
| `0x01` | 2 | 表情切换 `[cmd, index]` | stub（无 LCD，idx < 22 校验） |
| `0x02` | 2 | 动作切换 `[cmd, index]` | `SERVO_CH.send(RunAction(idx))`，idx < 16 |
| `0x03` | 3+N | 音频播放 `[cmd, len_hi, len_lo, data...]` | stub |
| `0x04` | 5 | 摄像头播放 `[cmd, ip0..3]` | 日志（相机 IP 已在初始化时由设备发给服务器） |
| `0x05` | 993 | LCD 帧播放 `[cmd, 8*124字节]` | stub（无 LCD） |
| `0x06` | 2+N | 自定义舵机 `[cmd, len, (id2+pos2+dur2)*N]` | `SERVO_CH.send(Dynamic{id, pos, dur})`，大端序 |
| `0x07` | 2 | 语音播报 `[cmd, code]` | `AUDIO_CH.send(code)`，code ∈ [1,6] |

每条命令处理后发送 `0x00` ACK。

---

## 预留引脚（模块内部占用，禁止使用）

| GPIO 范围 | 用途 |
|-----------|------|
| GPIO27–32 | SPI Flash |
| GPIO33–37 | Octal PSRAM |

---

## 模块架构

```
src/
├── lib.rs          # 模块声明
├── channels.rs     # Embassy Channel（替代 FreeRTOS StreamBuffer）
├── monitor.rs      # 监控任务（心跳日志，对应 C++ MonitorTask）
├── servo.rs        # 舵机总线驱动（对应 C++ servo.hpp/task.cpp）
├── audio.rs        # 音频 TTS 驱动（对应 C++ AudioTask）
├── camera.rs       # 摄像头 AT 命令驱动（对应 C++ CameraModule）
├── controller.rs   # TCP 命令分发（对应 C++ ControllerTask）
└── bin/
    └── main.rs     # 入口：WiFi 初始化、外设配置、任务启动
```
