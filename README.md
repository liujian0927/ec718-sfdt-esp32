# EC718 SFDT SPI 4G 模组 + VoLTE 音频示例（ESP32-S3 主机）

ESP32-S3 通过一条 SFDT（SPI Full Duplex Transfer）全双工 SPI 链路对接 EC718（移芯 Cat.1 模组），
把 EC718 当作 4G 网卡 + AT 命令通道 + VoLTE 音频通道使用：

- 以太网帧、AT 命令/响应、通话 PCM 共用同一条 SPI，通过 SFDT 帧头 `type` 区分；
- 内置 EC718 复位、AT 初始化/拨号、SPIC `NET_INITIAL` 握手、DHCP；
- 支持 VoLTE 通话控制（MO 自动拨号 / MT 自动接听）和 ES8311 放音/录音；
- 支持下行 PCM 调试抓取，主机侧脚本可还原为 WAV。

## 平台与角色

| 项目 | 说明 |
|---|---|
| 主机 | ESP32-S3-DevKitC-1 N16R8，ESP-IDF 5.5+（`idf_component.yml` 要求 >=5.5.1） |
| 从机 | EC718 运行 SFDT slave 固件（不在本仓库） |
| 协议 | SFDT：Mode 1 SPI + DMA 整窗全双工 + MRDY/SRDY 窗口握手 |
| 网络 | ESP32 侧 lwIP + `espressif/iot_eth`，EC718 侧提供 DHCP/NAT |
| 音频 | SFDT `type=2` PCM 20 ms 帧，8K/16K，16-bit LE mono；ES8311 放音 + 麦克风上行 |

## 特性

- **AT + ETH + AUDIO 单链路复用**
  - `type=0`：以太网帧 / SPIC 控制消息
  - `type=1`：AT 命令、响应、URC
  - `type=2`：音频子头 + PCM/控制帧
- **SFDT 传输引擎**
  - SPI Mode 1，8 bit，MSB first，当前 16 MHz
  - 硬件 CS，完整窗口一次 DMA 收发，窗口 768~1600 字节
  - SRDY 上升沿中断触发窗口，MRDY 请求空闲从机
  - 支持跨窗口 RX 帧重组
  - 接收只按帧头 `payLoadLen` 取有效数据，忽略窗口尾部填充（EC718 短帧尾部可能是随机值，不保证为 `0xF0`）
  - ETH 双向软流控（帧头 `flowControl`），AT/音频不受 XOFF 影响
- **4G 初始化与网络**
  - 复位 EC718 → AT 检测/初始化 → SIM/网络注册 → 拨号 → SPIC `NET_INITIAL` 握手 → DHCP
  - 处理 `GEN_STATUS_IND` link up/down；link up 后启动 DHCP，以 DHCP 获取 IP 作为网络就绪条件
  - 当前未实现 ECRDY 自动检测与运行中重初始化；首次启动由 AT 检测重试覆盖
- **VoLTE 通话**
  - 来电：`RING` / `+CLIP`，等待 `AUDIO_MT_ANSWER_DELAY_MS` 后自动 `ATA`
  - 去电：开启 `AUDIO_MO_DIAL_ENABLE=1` 后，IMS 注册成功自动拨打 `AUDIO_MO_DIAL_NUMBER`（默认关闭，仅等待来电）
  - 接通：`+COLP` 上报 + `RATE ul` 从 0 变为 1/2
  - 挂断：`NO CARRIER` / `RATE ul` 回到 0
- **音频通道**
  - 下行：SFDT PCM → 120 ms ring → 时钟漂移补偿 → I2S TX → ES8311 DAC → PA
  - 上行：ES8311 ADC → I2S RX → 20 ms PCM → SFDT 上行队列 → EC718
  - 放音和录音拆成独立任务，支持单独关闭播放或录音
  - 采样率跟随 `RATE`：`hw = ulRate ? ulRate : dlRate`
  - 下行 8K↔16K 自动转换；上行严格按 `ulRate` 发送，不做重采样
- **调试**
  - `AUDIO_DOWNLINK_DUMP=1` + `tools/dump_downlink.py` 抓取下行 PCM 并还原 WAV
  - 可选 HTTP 下载/上传测速代码（默认关闭，测试地址需自行配置）

## 硬件连接

### SPI / 控制信号（ESP32-S3-DevKitC-1 N16R8）

| 信号 | ESP32-S3 | EC718 | 说明 |
|---|---|---|---|
| SCLK | GPIO12 | SPI0 CLK | SPI2(FSPI) IO_MUX 原生 CLK |
| MOSI | GPIO11 | SPI0 MOSI | 同名直连 |
| MISO | GPIO13 | SPI0 MISO | 同名直连 |
| CS | GPIO10 | SPI0 SS | **必须连接**，硬件自动 CS |
| MRDY | GPIO4 | MRDY | 主机请求窗口，空闲低 |
| SRDY | GPIO5 | SRDY | 从机就绪，**上升沿中断** |
| RESET | GPIO6 | RESET | 低电平复位；主机启动时拉低 10 ms，释放后等 1 s |
| 按键 | GPIO1 | — | 复位按键（可选） |

> 不可用引脚：GPIO26–32（内部 flash）、GPIO33–37（N16R8 Octal PSRAM）、
> GPIO19/20（USB）、GPIO43/44（UART0）、GPIO0/3/45/46（strapping）、GPIO48（板载 RGB）。

> **SPI 必须使用 DMA 整窗连续时钟。** EC718 是 SPI 从机，接收完全依赖主控 SCLK；
> 禁止用 CPU 逐字节/分段模拟时钟或拆多个 CS transaction，否则会导致从机短帧、丢帧。
> 详见 `docs/SFDT_主控MCU移植指南.md` 第 1 章。

### ES8311 codec（放音 + 录音）

| 信号 | ESP32-S3 | ES8311 | 说明 |
|---|---|---|---|
| I2C SDA | GPIO8 | SDA | 7-bit 地址 0x18（CE 接地） |
| I2C SCL | GPIO9 | SCL | |
| I2S MCLK | GPIO14 | MCLK | 256 × fs（8k→2.048 MHz，16k→4.096 MHz） |
| I2S BCLK | GPIO15 | SCLK/BCLK | |
| I2S WS | GPIO16 | LRCK | |
| I2S DOUT | GPIO17 | SDIN | ESP32 放音 → codec |
| I2S DIN | GPIO18 | SDOUT | codec 麦克风 → ESP32 |
| PA_EN | GPIO21 | PA 使能 | 高有效 |
| MIC | — | MIC 输入 | 模拟麦克风 |

当前默认音频参数（`main/sfdt_modem/audio_codec.h`）：

- 放音音量 `kOutVolume = 70`（0..100）
- MIC 增益 `kMicGainReg16 = 0x24`（24 dB）
- ring 120 ms；启动预填充 60 ms；目标水位 40 ms；低水位 20 ms；高水位 60 ms
- DMA 3 × 20 ms；淡入淡出 10 ms
- 漂移补偿 ±1000 ppm，连续 2 个 20 ms 块越界触发
- 任务：`audio_codec` 优先级 20（控制 + 放音），`audio_rec` 优先级 19（录音）

## 当前默认行为

`main/main.cc` 顶部默认开关：

| 宏 | 默认值 | 说明 |
|---|---:|---|
| `USE_AUDIO_TEST` | 1 | 启动通话/音频任务 |
| `AUDIO_ES8311_ENABLE` | 1 | 启用 ES8311 放音 + 麦克风上行 |
| `AUDIO_MO_UPLINK` | 1 | 通话中发送麦克风上行 PCM |
| `AUDIO_FIXED_VOICE_TEST` | 0 | 关闭内置固定人声上行 |
| `AUDIO_DOWNLINK_DUMP` | 0 | 关闭下行 PCM 串口抓取 |
| `AUDIO_MO_DIAL_ENABLE` | 0 | 关闭自动去电，只被动等待来电；置 1 后 IMS 就绪自动拨打 `AUDIO_MO_DIAL_NUMBER` |
| `AUDIO_MO_DIAL_NUMBER` | `"10000"` | 开启 MO 自动拨号时使用的测试号码，使用前改成实际号码 |
| `AUDIO_MT_ANSWER_DELAY_MS` | 8000 | MT 响铃 8 s 后仍在响铃则自动发送 `ATA` |
| `USE_HTTP_DOWNLOAD_TEST` | 0 | HTTP 下载测速（默认关闭） |
| `USE_HTTP_UPLOAD_TEST` | 0 | HTTP 上传测速（默认关闭） |
| `USE_AT_COMMAND_TEST` | 0 | AT 通道测试（默认关闭） |

启动流程：

```text
app_main
  → 复位 EC718（GPIO6 低 10 ms → 高 → 等 1000 ms）
  → 启动 SFDT 传输任务，AT 初始化/拨号
  → SPIC NET_INITIAL 握手
  → WAN link up → DHCP 获取 IP（默认 192.168.10.2）
  → 若支持通话：启动 audio_test / audio_codec / audio_rec
       MT（默认）：等待 RING/+CLIP，响铃超时自动 ATA
       MO（AUDIO_MO_DIAL_ENABLE=1）：收到 IMS 语音就绪后自动拨打 AUDIO_MO_DIAL_NUMBER
  → 通话中按 20 ms 节奏处理上下行 PCM
```

> 当前 718 固件通话接通以 `+COLP` 上报和 `RATE ul 0→1/2` 为准，没有 `CONNECT` / `BUSY`；
> 下行控制帧只发送 `CAPS` / `RATE`，不下发 `MUTE` / `VOL`。

## 快速开始

要求 ESP-IDF v5.5+：

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash monitor
```

使用前请先确认：

1. 硬件按上表连接，尤其 CS、MRDY、SRDY、RESET；
2. 当前默认 `AUDIO_MO_DIAL_ENABLE=0`，只等待来电；如需自动去电，把它置 1 并把
   `main/main.cc` 中的 `AUDIO_MO_DIAL_NUMBER` 改成本地实际可拨打的号码；
3. EC718 已烧录对应的 SFDT slave 固件并插入可用 SIM 卡；
4. 如需测速，再打开 `USE_HTTP_DOWNLOAD_TEST` / `USE_HTTP_UPLOAD_TEST` 并填写测试 URL。

### 可选：HTTP 测速服务器

本仓库不包含测速服务器，代码中默认地址为空（`"http://"`），默认也不执行测速。需要测试时：

| 测试 | 修改位置 | 要求 |
|---|---|---|
| 下载测速 | `main.cc` 中 `test_url` | 可下载文件 URL，如 `http://<你的服务器>/speedtest.bin`，建议 ≥1 MB |
| 上传测速 | `TestHttpClientUpload("http://")` | 接受 `POST` 的 URL，程序流式上传 2 MB；响应状态码仅打印 |

## 下行 PCM 抓取

用于人耳试听回铃音、对端语音，或排查破音/断流/欠载。

1. 把 `main/main.cc` 中 `AUDIO_DOWNLINK_DUMP` 改为 `1`，重新编译烧录；
2. 主机安装 `pyserial`：

```bash
pip install pyserial
```

3. 运行脚本（端口是 ESP32 的 USB-Serial-JTAG 串口）：

```bash
python tools/dump_downlink.py -p COM14 -d 30 -o dl_dump.wav
```

- 支持 `Ctrl+C` 提前结束，已抓内容仍会解析保存；
- 输出三件套：`dl_dump.wav`、`dl_dump.raw`、`dl_dump.txt`；
- 抓完后记得把 `AUDIO_DOWNLINK_DUMP` 改回 `0`；
- 抓包结果文件 `tools/dl_dump.*` 已在 `.gitignore` 中忽略，不建议提交进仓库。

## 关键配置（`sdkconfig.defaults`）

| 配置 | 值 | 说明 |
|---|---|---|
| `CONFIG_LWIP_TCP_TMR_INTERVAL` | 500 | TCP 慢定时器 500 ms |
| `CONFIG_LWIP_TCP_RTO_TIME` | 2000 | 实际 RTO = 2 s，覆盖 4G RTT 尖峰 |
| `CONFIG_LWIP_TCP_SND_BUF_DEFAULT` | 65535 | 上行发送缓冲（无窗口缩放上限） |
| `CONFIG_LWIP_TCP_WND_DEFAULT` | 65535 | 下行接收窗口 |
| `CONFIG_LWIP_TCP_RECVMBOX_SIZE` | 47 | 按 `WND/MSS + 2` 计算 |
| `CONFIG_ESP_NETIF_RECEIVE_REPORT_ERRORS` | y | 让驱动感知收包失败，触发主机 XOFF 流控 |
| SPI 时钟 | 16 MHz | 在 `main/main.cc` 的 `SfdtModem::Config` 配置 |

## 参考性能（16 MHz）

| 方向 | FDD 卡 | TDD 卡 |
|---|---|---|
| 下载 | 约 950~1000 KB/s | 约 800 KB/s |
| 上传 | 约 500 KB/s | 约 115 KB/s（上行空口受限） |

实际结果取决于服务器、运营商网络和信号质量。

## 目录结构

```text
ec718-sfdt-esp32/
├── main/
│   ├── main.cc                      # 入口：复位、4G 初始化、通话事件、测速/抓包
│   ├── sfdt_modem/
│   │   ├── sfdt_modem.h/.cc         # SFDT 传输引擎、AT/ETH/SPIC/音频通道
│   │   ├── sfdt_audio.h/.cc         # 音频子头/RATE/CAPS/PCM 解析与上行队列
│   │   ├── audio_codec.h/.cc        # ES8311 放音/录音、I2S 任务、缓冲、漂移补偿
│   │   ├── sfdt_pcm_dump.h/.cc      # 下行 PCM 抓包输出
│   │   └── sfdt_test_voice.h        # 内置测试人声 PCM
│   ├── CMakeLists.txt
│   └── idf_component.yml            # 依赖：iot_eth、esp_codec_dev
├── docs/
│   └── SFDT_主控MCU移植指南.md       # 面向其他 MCU 厂商的 SFDT 协议/移植说明
├── tools/
│   └── dump_downlink.py             # 下行 PCM 抓包还原工具
├── partitions.csv
├── sdkconfig.defaults
├── CMakeLists.txt                   # project(ec718-sfdt-esp32)
└── README.md
```

> `build/`、`sdkconfig`、`sdkconfig.old`、`dependencies.lock`、`managed_components/`
> 为构建/组件管理产物，已在 `.gitignore` 中忽略。

## 文档

- [`docs/SFDT_主控MCU移植指南.md`](docs/SFDT_主控MCU移植指南.md)
  - 硬件与 SPI 物理层要求
  - SFDT 帧格式、校验、窗口握手 MRDY/SRDY
  - ETH/AT/AUDIO 分发与流控规则
  - 启动、AT 初始化、SPIC 握手
  - 通话 URC 与音频通道（8K/16K PCM、RATE/CAPS、上下行时序）
  - 主控软件架构、网络栈参数、移植检查清单

## 说明

- 本仓库只包含**主控（ESP32）侧**代码；EC718 从机固件独立提供，不在本仓库。
- AT 通道不依赖 SPIC 握手，SPI 通了就能发 AT；SPIC `NET_INITIAL` 只启动网卡数据路径，放在 AT 拨号之后。
- 默认启用 ES8311 放音和麦克风上行；只做链路/协议验证时可在 `audio_codec.h` 单独关闭
  `AUDIO_CODEC_ENABLE_PLAYBACK` / `AUDIO_CODEC_ENABLE_RECORD`。
- 当前默认 `AUDIO_MO_DIAL_ENABLE=0`，不会自动拨号；需要自动去电时改为 1 并配置 `AUDIO_MO_DIAL_NUMBER`。

## License

Apache-2.0（见源文件头部 SPDX 标识）。
