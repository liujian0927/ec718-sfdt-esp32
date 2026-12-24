# SFDT（SPI Full Duplex Transfer）主控 MCU 移植指南

适用对象：需要在**非 ESP32 主控 MCU** 上实现 SFDT 主机端，与 EC718（SFDT 从机）对接以太网、AT、VoLTE 通话和音频的固件/系统工程师。

本文只描述 **EC718 对外可观察的协议、时序和集成要求**，不依赖 ESP-IDF、FreeRTOS 或 lwIP；EC718 固件视为黑盒。文中的参考参数来自已验证的 ESP32-S3 + EC718 双板方案，可按目标 MCU 的外设和 RTOS 调整，但**硬性协议要求**不能变。

---

## 0. 一页速览

```text
主控 MCU（SPI Master）  <==== SFDT 全双工 SPI ====>  EC718（SPI Slave）
                               MRDY / SRDY / CS / CLK / MOSI / MISO / RESET
```

| 项目 | 要求 |
|---|---|
| SPI 模式 | Mode 1：CPOL=0，CPHA=1；8 bit；MSB first |
| SPI 时钟 | 建议先用 16 MHz；EC718 侧参考配置 20 MHz |
| 传输方式 | **必须使用 SPI DMA 连续完成整个窗口**；禁止 GPIO 模拟 SPI、按字节轮询、窗口中途停顿或拆 transaction |
| 窗口长度 | 每窗最大 1600 字节；协议上可小到 256 字节，**推荐不小于 768 字节**，避免 16K 音频帧/常见 AT 帧被拆分或丢弃 |
| 握手信号 | MRDY：主机→从机，请求窗口；SRDY：从机→主机，窗口已就绪，**必须用上升沿中断** |
| 帧类型 | `type=0` ETH/SPIC；`type=1` AT；`type=2` AUDIO；`type=3` 保留 |
| 流控 | 帧头 1 bit，仅 `type=ETH` 有效；AT/音频不参与流控 |
| AT 通道 | 不依赖 SPIC 握手；SPI 通了就可以收发 AT |
| 网络数据 | 完成 AT 初始化/拨号后发 SPIC `NET_INITIAL`，之后跑 DHCP/TCP-IP |
| 音频通话 | 20 ms/帧 PCM（8K/16K，16-bit mono）；`RATE/CAPS` 控制帧协调；无 ACK/重传 |
| 启动时序 | RESET 低 ≥10 ms → 释放 → 等约 1 s → AT 初始化 → 拨号 → SPIC 握手 → DHCP |

---

## 1. 硬件连接

### 1.1 信号定义

| 信号 | 方向（主机视角） | 说明 |
|---|---|---|
| SCLK | 输出 | SPI 时钟；EC718 为从机，SCLK 完全由主机提供 |
| MOSI | 输出 | 主机发送 → EC718 接收 |
| MISO | 输入 | EC718 发送 → 主机接收 |
| CS | 输出 | 片选低有效；每次窗口一个完整事务，窗口中途不要抬 CS |
| MRDY | 输出 | Master Ready，主机请求窗口；空闲低，输出高脉冲唤醒从机 |
| SRDY | 输入 | Slave Ready，从机已武装 DMA；**上升沿表示窗口就绪**，建议内部下拉 |
| RESET | 输出 | EC718 复位，低有效；建议保留用于冷启动/异常恢复 |

### 1.2 物理层要求

1. **SPI 必须 DMA 全双工整窗传输**
   - EC718 从机每个窗口按最大帧长 1600 字节武装接收 DMA；
   - 主机一次连续打完 `txNum` 字节，不能中途停时钟、拆多个 CS transaction、GPIO 模拟或逐字节轮询；
   - TX/RX 长度一致，DMA 缓冲放在 DMA 可访问且满足对齐要求的内存；
   - 传输完成后由 DMA 完成中断通知任务，CPU 在窗口外解析 RX 缓冲。

2. **窗口长度**
   - `txNum` 范围 **4 ~ 1600 字节**（4 字节 SFDT 头 + payload）；
   - 推荐公式：
     ```text
     txNum = max(payloadLen + 4, pendingRxBytes, 768)
     txNum = min(txNum, 1600)
     ```
   - **发送方向（主机→EC718）**：一帧必须完整落在单个窗口内，即 `payLoadLen + 4 <= txNum`，否则 EC718 会按 corrupt 丢弃；
   - **接收方向（EC718→主机）**：如果 EC718 的帧长超过主机本次 clock 的长度，EC718 会把剩余部分放到后续窗口续发，主机必须按绝对偏移拼接（见 3.5）；
   - 窗口可小到 256 B，但低于 768 B 时 16K 音频帧（648 B）会被拆到多个窗口，AT/控制帧也更易被拆或丢弃，因此推荐窗口下限取 768；
   - 最坏情况直接使用 1600 字节窗口，协议上完全兼容；
   - **填充规则（方向不同）**：
     - 主机发送（主机→EC718）：payload 结束后不足 `txNum` 的部分建议填 `0xF0`；
     - EC718 发送（EC718→主机）：如果有效帧长小于主机本次 clock 的窗口长度，窗口尾部剩余字节**不保证为 `0xF0`，可能是随机值**。主机必须只按帧头 `payLoadLen` 读取有效 payload，忽略 `4 + payLoadLen` 之后的所有字节，不能依赖填充值做解析、校验或长度判断。

3. **SRDY 必须是上升沿中断**
   - 只能用上升沿触发 SPI 传输；
   - 禁止用电平触发，禁止“看到 SRDY 高就开始 clock”；
   - 从机拉高 SRDY 后等待主机时钟，传输完成或超时后会拉低再重新武装；高电平期间不能当作持续就绪。

4. **SPI 参数**
   - Mode 1：`CPOL=0, CPHA=1`；
   - 8 bit，MSB first；
   - EC718 参考配置 20 MHz，建议主机先用 16 MHz 验证，稳定后再评估 20 MHz。

---

## 2. SFDT 帧格式

### 2.1 4 字节帧头

帧头逻辑上是小端 32 位位域，但**建议按字节解析/组包**，不要依赖编译器位域布局：

| 字节/位 | 字段 | 位宽 | 说明 |
|---|---|---:|---|
| 字节 0 + 字节 1 低 4 位 | `payLoadLen` | 12 | 负载字节数，不含 4 字节头；最大 4095，实际受 1596 限制 |
| 字节 1 高 4 位 | `seqNo` | 4 | 调试用序号，4 位回绕；从机不校验连续性 |
| 字节 2 bit0 | `flowControl` | 1 | 0 = XON（允许对方发 ETH），1 = XOFF |
| 字节 2 bit1 | `bContinue` | 1 | 请求对端立即再武装一个窗口（ETH 连续发送用；AT/音频不置位） |
| 字节 2 bit2..3 | `type` | 2 | 0 = ETH，1 = AT，2 = AUDIO，3 = 保留 |
| 字节 2 bit4..7 | `resv` | 4 | 置 0 |
| 字节 3 | `checkSum` | 8 | 只覆盖字节 0~2 |

### 2.2 组包/校验代码（MCU 无关）

```c
/* buf[0..3] */
buf[0] = (uint8_t)(payLoadLen & 0xFF);
buf[1] = (uint8_t)(((payLoadLen >> 8) & 0x0F) | ((seqNo & 0x0F) << 4));
buf[2] = (uint8_t)((flowControl & 0x01) |
                   ((bContinue & 0x01) << 1) |
                   ((type & 0x03) << 2));
uint32_t sum = (uint32_t)buf[0] + buf[1] + buf[2];
buf[3] = (uint8_t)((sum >> 8) ^ sum ^ 0x03);
```

解析：

```c
uint16_t payLoadLen = (uint16_t)(h[0] | ((h[1] & 0x0F) << 8));
uint8_t  seqNo      = (uint8_t)((h[1] >> 4) & 0x0F);
uint8_t  flowControl= (uint8_t)(h[2] & 0x01);
uint8_t  bContinue  = (uint8_t)((h[2] >> 1) & 0x01);
uint8_t  type       = (uint8_t)((h[2] >> 2) & 0x03);

uint32_t sum = (uint32_t)h[0] + h[1] + h[2];
uint8_t  csum = (uint8_t)((sum >> 8) ^ sum ^ 0x03);
/* csum == h[3] 才处理 payload */
```

注意：

- 校验只覆盖帧头字节 0~2，**不覆盖 payload**；
- payload 为 `payLoadLen` 字节；`4 + payLoadLen` 之后的填充/剩余字节必须忽略，不要假设一定是 `0xF0`（EC718 发送短帧时可能是随机值）；
- 校验失败（包括空闲回显的 `0xF0F0...`、`00...`、`FF...`）一律**静默丢弃**，不是协议错误；
- `type=ETH` 的 payload 可以是普通以太网帧，也可以是以 `"SPIC"` 开头的控制消息。

### 2.3 示例

SPIC `NET_INITIAL`（`payLoadLen=24`，`seqNo=3`，`flowControl=0`，`bContinue=0`，`type=0`）：

```text
18 30 00 4B | 53 50 49 43 02 04 18 00 00 00 00 00 | 01 00 00 00 01 00 00 00 40 06 00 00
^^^^^^^^^^^   ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^   ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
4B SFDT 头    12B SPIC 头                            12B SpicNetInitialMsg_t body
```

主机发送时后面填 `0xF0` 到 `txNum`；接收方向同样只按 `payLoadLen` 截断，忽略尾部字节。

16K 下行 PCM 帧（`seqNo=0`，`payLoadLen=644=0x284`，`type=2`）：

```text
84 20 08 AF | 01 02 00 00 | 640 字节 PCM（16-bit LE mono）
^^^^^^^^^^^   ^^^^^^^^^^^
4B SFDT 头    4B 音频子头
```

---

## 3. 窗口握手：MRDY / SRDY

### 3.1 基本语义

- **窗口（window）**：一次连续的全双工 SPI DMA 传输，双方各发一帧、各收一帧；
- **MRDY**：主机请求窗口；空闲为低，需要时输出高脉冲唤醒从机；
- **SRDY**：从机武装好 DMA 后输出高脉冲；主机检测到上升沿后时钟一窗；传输完成或超时后从机拉低 SRDY；
- 从机自己有数据（AT/音频/ETH）或收到 MRDY 后都会武装并拉高 SRDY，主机可直接复用这个边沿把自己的 TX 帧搭同一窗发出，不需要再发 MRDY。

### 3.2 三条硬规则

1. **一个 SRDY 上升沿 = 一个窗口**；主机消耗掉边沿后必须清零边沿标志；
2. **只有新的 SRDY 上升沿才允许启动 SPI 时钟**；
3. **MRDY 只在没有 SRDY 边沿时用于请求窗口**，不要每次无条件发 MRDY。

### 3.3 SRDY 边沿去重

从机在超时重试时可能产生多个 SRDY 上升沿，主机要锁存边沿：

```c
/* SRDY 上升沿 ISR */
if (!srdy_edge_pending) {
    srdy_edge_pending = true;
    notify_transfer_task_from_isr();
}

/* 每个窗口开始传输前 */
srdy_edge_pending = false;
```

### 3.4 主机传输任务参考状态机

```c
mrdy_low();
for (;;) {
    /* 等待 TX 队列 / SRDY 上升沿 / XOFF 到期 / Stop */
    wait_event_with_timeout(queues, xoff_expiry);

    bool continuation = (pending_rx_bytes != 0);

    if (!continuation && !have_srdy_edge) {
        if (!srdy_is_high()) {
            mrdy_high();          /* 唤醒空闲从机 */
        }
        while (!have_srdy_edge && !stop) {
            if (wait_srdy_edge(timeout) == TIMEOUT) {
                mrdy_low();
                /* 递增超时后重试；通话中保持 20ms 节奏 */
                mrdy_high();
            }
        }
        mrdy_low();
    }

    payload = pick_next_tx_frame();          /* AUDIO > AT > ETH(受 XOFF 限制) */

    txNum = max(payload_len + 4, pending_rx_bytes, 768);
    txNum = min(txNum, 1600);
    fill_tail_0xF0(tx_buf, txNum, payload_len + 4);

    have_srdy_edge = false;
    spi_dma_full_duplex(tx_buf, rx_buf, txNum);

    parse_rx_frame(rx_buf, txNum);
}
```

### 3.5 跨窗口接收

如果从机发送的帧比主机本次 clock 的长度长，会被拆到多个窗口：

```text
主机第一次 clock txNum 字节
→ 校验 RX 头，得到 payLoadLen
→ 若 payLoadLen + 4 > txNum：
     记录 pending_rx_bytes = payLoadLen + 4 - txNum
     将本次收到的头/前段保存到组装缓冲
→ 下一窗口继续沿用 pending 状态
     收到的新片段按绝对偏移追加到组装缓冲（注意 DMA 缓冲每次从 0 开始）
→ 收满后统一分发
```

**不能把每个窗口的 RX 缓冲直接当成完整帧投递**，必须按绝对偏移拼接。

### 3.6 典型时序

**从机主动发送（下载主路径）**

```text
主机                                  从机
 |                                     | 有数据 → 武装 DMA → SRDY 拉高
 | <──────────── SRDY 上升沿 ─────────┘
 | ═══════ 全双工时钟 txNum 字节 ════> |
 |                                     | 传输完成 → SRDY 拉低
 |                                     | 解析主机同窗发来的帧
```

**主机主动发送（从机空闲）**

```text
主机                                  从机
 | 有 TX 帧、无 SRDY 边沿 → MRDY 高脉冲 > | 唤醒 → 武装 DMA → SRDY 拉高
 | <──────────── SRDY 上升沿 ─────────┘
 | MRDY 降低
 | ═══════ 全双工时钟 txNum 字节 ════> |
```

**双方都有数据**

从机拉高 SRDY 后，主机直接利用该边沿把自己的 TX 帧放同一窗口发送，不需要 MRDY。

### 3.7 超时参考

| 场景 | 等待超时参考 |
|---|---:|
| 空闲 / 无通话 | 200 ms（失败后递增，如 200→1200→2200） |
| 通话中（音频实时） | 约 20 ms 超时重试，保证 20 ms 音频节奏 |
| 从机长时间无响应 | 重发 MRDY；仍无响应则复位/重走初始化，并累计错误计数 |

---

## 4. 帧类型与流控

### 4.1 类型分发

```c
switch (type) {
case 0: /* ETH：以太网帧或 SPIC 控制消息 */           break;
case 1: /* AT：交给 AT 命令/响应/URC 解析器 */         break;
case 2: /* AUDIO：音频子头 + PCM/控制帧 */             break;
default: /* 丢弃 */                                    break;
}
```

### 4.2 软件流控（仅 ETH）

帧头 `flowControl` 是**发送方对自己接收能力的声明**：

- 从机发 `type=ETH` 且 `flowControl=1`：从机请求主机停止发送 ETH（上传反压）；
- 主机发 `type=ETH` 且 `flowControl=1`：主机请求从机停止发送 ETH（下载反压）；
- **AT 帧和 AUDIO 帧不参与流控**：不能从它们更新流控状态，从机发送的 AT 头固定填 XON，音频帧头 FC 位也应忽略；
- SPIC 控制消息承载在 `type=ETH` 帧里，其 FC 位跟随 ETH 流控状态。

### 4.3 主机必须遵守的规则

1. 只从 `type=ETH` 的帧头更新从机流控状态；
2. AT、音频使用独立队列，不被 ETH XOFF 阻塞；
3. 从机 XOFF 时，主机**不出队 ETH 载荷**，但**不能停掉 SPI 窗口/传输任务**，要继续响应 SRDY 并 clock 空 ETH 窗口，让从机能把 XON/控制消息带回来；
4. 主机自身进入 XOFF 时：
   - 触发条件：网络栈接收缓冲满、pbuf/邮箱分配失败、RX 缓冲不足；
   - 只在网络接口 link up / 获得 IP 后才把接收失败视为拥塞；
   - 保持一段时间（参考 10 ms，每次新失败顺延）；
   - XOFF 期间没有 RX 帧，不能靠“连续成功 N 次”恢复，必须**定时到期**恢复；
   - 清 XOFF 后强制发一个 0 载荷 ETH 窗口，把 XON 送回从机；空闲等待必须带超时，否则双方都空闲时任务永远不会醒来发 XON；
5. 任何时刻都不要阻塞 SPI 传输任务。

### 4.4 队列建议

| 队列 | 建议深度 | 说明 |
|---|---:|---|
| ETH TX | 32 | 受从机 XOFF 阻塞 |
| AT TX | 8 | 独立，优先于 ETH，不受 XOFF 限制 |
| AUDIO TX（上行 PCM） | 4 | 与 EC718 侧 4 槽上行池匹配（约 80 ms 抖动吸收） |
| AT 响应/URC | 按 MCU 内存 | 按行或帧入队，不能阻塞传输任务 |

---

## 5. 初始化流程

### 5.1 复位与启动

```text
RESET 拉低 ≥10 ms
→ 释放 RESET（拉高）
→ 等待约 1000 ms 给 EC718 启动
→ 启动主机 SPI DMA + MRDY/SRDY 驱动 + SFDT 传输任务
→ AT 初始化 → SPIC 握手 → DHCP
```

EC718 AT 任务启动后会主动上报：

```text
\r\nECRDY\r\n
```

首次启动看到 ECRDY 是正常的。运行中再次收到 ECRDY 说明 EC718 异常复位/重启；下面是建议的异常恢复流程（**当前 ESP32 参考实现尚未实现运行中 ECRDY 的自动检测与重初始化**，仅首次启动由 AT 检测重试覆盖；移植到其他主控 MCU 时可按需要补充实现）：

- 结束当前通话/音频播放，关闭音频硬件或置静音；
- 网络接口 link down，停止 DHCP；
- 清空旧 TX/AT 队列和跨窗接收状态，重置 SPIC 握手状态；
- 重新执行 AT 初始化、拨号、SPIC NET_INITIAL 和 DHCP 流程；
- 不要在 SPI 传输任务/中断里直接重初始化，交给独立控制任务。

如果主机和模组没有连接 RESET 线，可以跳过硬件复位；此时模组可能仍在运行，必须依赖 `AT+ECNETDEVCTL?` 判断当前网卡状态，不要盲目重复拨号。

### 5.2 AT 通道规则

- 主机发 AT 命令 payload 格式：`命令 + '\r' + '\0'`；
- 响应可能按行拆成**多帧**到达，不能假设一帧包含完整响应；
- 主机按行累积，直到 `OK` / `ERROR` 结果码或超时；
- 收到结果码后建议再等待一小段静默窗口（参考 3×10 ms）吸收迟到帧/拆帧；
- 命令响应与 URC 共用 AT 通道，解析器必须把 URC 单独分发；
- 常见 URC/上报：`RING`、`+CLIP`、`+COLP`、`NO CARRIER`、`+CIREGU`、`+CEREG`；`ECRDY` 为启动/复位就绪提示，当前参考实现未自动处理；
- AT 通道不依赖 SPIC NET_INITIAL，EC718 收到 `type=AT` 直接交给 AT 引擎，因此可以先 AT 初始化/拨号，再做 SPIC 握手。

### 5.3 推荐 AT 初始化序列

> 以下为参考流程，具体命令支持情况以实际 EC718 固件版本为准。

| 步骤 | 发送命令 | 超时/重试 | 判定/说明 |
|---|---|---|---|
| 1 | `AT` | 2 s × 4 次 | 收到 `OK` 即 AT 通道通；启动时最多等约 1~2 s |
| 2 | `AT+CFUN=1` | 3 s | `OK`，进入全功能模式 |
| 3 | `AT+ECNETCFG?` | 1 s，最多 5 次，间隔 300 ms | 查询 `+ECNETCFG: "nat",<0\|1>`；刚启动可能只回裸 OK，需重试 |
| 4 | `AT+ECPCFG?` | 1 s，最多 5 次 | 查询 `"usbCtrl":<0\|1\|2>` |
| 5 | 若 nat==0 或 usbCtrl==0：配置 NAT/usbCtrl | 1 s × 3 次 | 仅在明确为 0 时预置，见下方命令 |
| 6 | `AT+ECRST`（仅配置变更时） | 500 ms | 模块重启；等待 ≥1.5 s 后重试 `AT`（最多 20×500 ms），再 `AT+CFUN=1` |
| 7 | `AT+CPIN?` | 1 s × 10 次，间隔 1 s | 等到 `+CPIN: READY`；`+CME ERROR: 14` SIM 忙继续等，`10` 无 SIM |
| 8 | `AT+CGSN=1` / `AT+ECICCID` / `AT+CGMR` | 1 s | 仅日志/诊断 |
| 9 | `AT+COLP?` | 1 s | 返回 `OK` 说明支持语音/通话，记录能力 |
| 10 | 若支持电话：`AT+ECURC="RING",1;+ECURC="NO CARRIER",1`、`AT+COLP=1;+CLIP=1`、`AT+CIREG=2` | 1 s × 3 | 使能来电/挂断/号码/IMS 注册 URC |
| 11 | `AT+CEREG=2`，轮询 `AT+CEREG?` | 1 s，总 60 s | `stat=1`（本地）或 `5`（漫游）表示注册成功；`3` 被拒 |
| 12 | `AT+ECNETDEVCTL?` | 1 s | 第 4 个字段为 1 表示网卡已启动；否则继续 |
| 13 | `AT+ECNETDEVCTL=2,1,1` | 5 s | 拨号；若返回失败但链路已 Connected（主机重启未重启模组），可继续 |
| 14 | SPIC `NET_INITIAL` 握手 | 见第 6 章 | 初始化数据通路；必须在 AT 序列最后执行 |
| 15 | DHCP（或静态 IP） | 按主机栈 | 获取 IP 后可跑 TCP/UDP/HTTP/MQTT |

NAT/usbCtrl 预置命令（步骤 5）：

```text
若 usbCtrl==0：AT+ECPCFG="usbCtrl",1
若 nat==0：    AT+ECNETCFG="nat",1,"192.168.10.2"
等待 ≥300 ms → AT+ECRST → 等待 ≥1500 ms → AT → AT+CFUN=1
```

说明：

- `ECNETCFG` 配置会自动保存；
- 第 12 步必须先查询再拨号，避免对已启动网卡重复拨号。

### 5.4 网络接口

- EC718 向主机提供以太网帧通道（SFDT `type=ETH`）；
- 主机把自己的以太网 MAC/驱动/网络栈绑定到 SPI 收发：
  - 收到的 ETH payload 交给网络栈；
  - 网络栈发出的以太网帧打包为 SFDT `type=ETH` 帧；
- EC718 侧提供 DHCP/NAT，默认地址参考：
  ```text
  主机 IP：192.168.10.2
  掩码：255.255.255.0
  网关：192.168.10.1
  ```
  推荐主机使用 DHCP；
- 收到 SPIC `GEN_STATUS_IND` 报告 WAN media connected 后 link up，启动 DHCP；
- 主机判定“网络可用/可上网”应以 **DHCP 成功获取 IP** 为准（例如 ESP-IDF 在 `IP_EVENT_ETH_GOT_IP` 后才发出网络 Connected 事件）；`GEN_STATUS_IND` 只表示媒体链路 up，本身不代表已拿到 IP；
- 收到 media disconnected 后 link down，停止 DHCP/上层访问，等待恢复或重初始化。

---

## 6. SPIC 控制平面（承载在 `type=ETH` 帧内）

### 6.1 消息格式

当 `type=ETH` 的 payload 前 4 字节为 `"SPIC"`（`53 50 49 43`，小端 `0x43495053`）时，按 SPIC 控制消息解析：

| 偏移 | 长度 | 字段 | 说明 |
|---|---:|---|---|
| 0 | 4 | magic | `"SPIC"` |
| 4 | 2 | type | 小端消息类型 |
| 6 | 2 | length | 消息长度，**含 12B 头** |
| 8 | 4 | reserved | 0 |
| 12 | ... | body | 消息体，小端 |

### 6.2 NET_INITIAL 数据路径握手

主机在 AT 初始化/拨号完成后发送 `NET_INITIAL`，携带 12 字节 body：

```text
类型：0x0402
长度：0x0018（24 字节 = 12B SPIC 头 + 12B body）
payload：
53 50 49 43  02 04  18 00  00 00 00 00 | 01 00 00 00 | 01 00 00 00 | 40 06 00 00
SPIC 头（12B）                           | sid=1       | majVer=1    | maxXferSize=1600
                                         |             | minVer=0    |
```

请求 body（`SpicNetInitialMsg_t`，小端）：

| body 偏移 | 字段 | 说明 |
|---:|---|---|
| 0 | `sid` u32 | 会话 ID，由主机指定，例如 `1` |
| 4 | `majVer` u16 | 主版本，由主机指定，例如 `1` |
| 6 | `minVer` u16 | 次版本，由主机指定，例如 `0` |
| 8 | `maxXferSize` u32 | 主机单次传输上限，例如 `1600` |

EC718 返回 `NET_INITIAL_CMPLT`（`0x8402`），body 至少 20 字节：

| body 偏移 | 字段 | 说明 |
|---:|---|---|
| 0 | `sid` u32 | 回显主机发送的 `sid` |
| 4 | `status` u32 | **0 = 成功**，非 0 失败重试 |
| 8 | `majVer` u16 | 回显主机发送的 `majVer` |
| 10 | `minVer` u16 | 回显主机发送的 `minVer` |
| 12 | `maxXferSize` u32 | EC718 实际最大传输尺寸 |
| 16 | `maxPktsPerXfer` u16 | 每次最大包数 |
| 18 | `pktAlignValue` u16 | 对齐值 |

注意：

- **只以 `status == 0` 判断握手成功**；
- `sid`/`majVer`/`minVer` 是主机发送、EC718 回显的字段，主机应发送完整的 12 字节 body（`len=0x18`）；
- `maxXferSize`/`maxPktsPerXfer`/`pktAlignValue` 以 EC718 在 `NET_INITIAL_CMPLT` 中返回的实际值为准；
- 握手失败或超时按“重新发送 NET_INITIAL + 等 CMPLT”重试，空闲时循环重试，初始化阶段用总超时控制；
- 数据路径状态由从机后续 `GEN_STATUS_IND` 上报驱动。

### 6.3 状态/通知消息

| 消息 | 类型 | body 前 4 字节 | 说明 |
|---|---:|---|---|
| `GEN_STATUS_IND` | `0x8001` | `status` u32 | `0xF0000003` = WAN media 连接；`0xF0000004` = 断开；参考实现把非断开状态都按 link up 处理 |
| `NET_RESET_CMPLT` | `0x8401` | `status` u32 | 网络复位完成，可记录/忽略 |

body 数据位于 payload 偏移 12 之后，不要和 SPIC 头里的 type/len 混淆。

---

## 7. 通话控制与 AT URC

### 7.1 主/被叫流程

主叫（MO）：

1. 等待 `AT+CEREG?` 注册成功（stat 1/5）和 `+CIREGU: 1,...`（ext_info bit0 表示语音可用）；
2. 发送 `ATD<号码>;`，返回 `OK` 后进入呼叫建立；
3. 接通时上报 `+COLP: "<号码>",<type>`（需开启 `AT+COLP=1`），可作为接通指示；
4. 同时 `RATE` 的 `ul` 从 `0` 变为 `1/2`，表示上行录音/音频通路开启；
5. 通话中语音通过 SFDT `type=AUDIO` 传输；
6. 挂断发送 `ATH`。

被叫（MT）：

1. 收到 `RING`，可选 `+CLIP: "<号码>"`；
2. 发送 `ATA` 接听，或发送 `ATH` 拒接；
3. 接通后 `RATE ul` 变为 `1/2`；
4. 收到 `NO CARRIER` 或 `RATE ul` 回到 `0` 时结束通话状态并清理音频。

> 当前 718 VoLTE 通话流程**没有 `CONNECT`，也没有 `BUSY`**；接通看 `+COLP` 上报，并用 `RATE ul 0→1/2` 确认音频通路真正开启。

### 7.2 URC/行语义

| URC/行 | 含义 | 主机动作 |
|---|---|---|
| `RING` | 来电振铃 | 上报来电事件 |
| `+CLIP: "number"` | 来电号码 | 更新来电显示 |
| `+COLP: "number",<type>` | 呼叫接通/被叫号码上报 | 作为接通指示，上报通话连接事件 |
| `NO CARRIER` | 挂断/通话结束 | 结束通话状态，清理音频 |
| `+CIREGU: 1,5` | IMS 注册且支持语音（bit0）+短信 | 可拨打电话 |
| `+CIREGU: 0,...` | IMS 未注册/无语音 | 不可拨打 |
| `ECRDY` | AT 任务就绪/复位后重新就绪 | 首次忽略；运行中重初始化需主控自行实现，当前参考实现未实现 |
| `+CEREG: ...` | 4G 网络注册状态 | stat 1/5 可用，3 被拒 |

---

## 8. 音频通道（`type=2`）

### 8.1 帧格式

```text
[4B SFDT frame header][4B audio sub-header][音频 payload]
```

4 字节音频子头：

| 偏移 | 字段 | 说明 |
|---|---|---|
| 0 | `subType` | 媒体/控制类型 |
| 1 | `p0` | 随 `subType` 定义 |
| 2 | `p1` | 随 `subType` 定义 |
| 3 | `seq` | 媒体序号，8 位回绕，仅调试用 |

**媒体帧**

| subType | 类型 | p0 | p1 | payload |
|---:|---|---|---|---|
| `0x01` | PCM | rate：1=8K，2=16K | flags | 原始 PCM：8K=320 B，16K=640 B |
| `0x02` | OPUS | 帧长 ms | flags | OPUS 包（预留） |
| `0x03` | AMR-NB | frame type | flags | AMR 帧（预留） |
| `0x04` | AMR-WB | frame type | flags | AMR 帧（预留） |
| `0x05` | EVS | frame type | flags | EVS 帧（预留） |

当前 EC718 固件实际只支持 PCM，其他类型收到可丢弃。

- PCM 固定 **20 ms/帧**，16-bit 小端，单声道；
- 8 kHz：PCM 320 B，音频 payload 324 B，SFDT 帧总长 328 B；
- 16 kHz：PCM 640 B，音频 payload 644 B，SFDT 帧总长 648 B；
- 帧头 `flowControl` 对音频无效。

**控制帧（无音频负载，`payLoadLen=4`）**

| subType | 名称 | p0 | p1 | 说明 |
|---:|---|---|---|---|
| `0x10` | `RATE` | 下行速率 | 上行速率 | 0=无音频/停止，1=8K，2=16K |
| `0x11` | `MUTE` | 0/1 | 0 | 保留，当前 718 固件不下发 |
| `0x12` | `VOL` | 0..100 | 0 | 保留，当前 718 固件不下发 |
| `0x13` | `CAPS` | codec 位图 | rate 位图 | 当前：codec=0x01（PCM），rate=0x03（8K+16K） |

说明：

- 媒体初始化时 EC718 通常先发 `CAPS(p0=0x01,p1=0x03)`，再发 `RATE(p0=dlRate,p1=ulRate)`；
- 当前 718 固件下行控制帧只发送 `CAPS` 和 `RATE`，**不发送 `MUTE`/`VOL`**；主控收到可忽略，不应依赖它们；
- `RATE`/`CAPS` 只在值变化时发送；主机中途重启可能收不到当前速率：
  - 下行速率可从 PCM 帧 `p0` 或 payload 长度推断；
  - 上行速率无法可靠推断，建议挂断重拨或在本地保留上次状态；
- `RATE ul=0` 表示 EC718 尚未开录音/未接听；`ul=1/2` 表示已开始录音（接听）；
- 通话结束/停止录音时 EC718 发 `RATE ul=0`，通常随后发 `dl=0`。

### 8.2 下行音频（EC718 → 主控）

- **方向**：网络语音、早期媒体、回铃、本地提示音、来电铃声等均由 EC718 下发；
- **速率**：以 `RATE` 宣布的 `dlRate` 为准；本地音源与通话速率不一致时 EC718 自动做 8K↔16K 转换；
- **流**：实时流，无 ACK/重传；可能因 DTX/静音/提示音切换出现无帧空档，不能据此判链路故障；
- **本地提示音/铃声**：EC718 本地提示音或来电铃声播放期间，下行由本地音源占据，网络语音帧可能不出现；停止后恢复；
- **码率变化**：EC718 先发 `RATE`，再发新速率 PCM；旧速率已排队帧会被丢弃；主机以新 `RATE` 为准重新配置播放；
- **VOL/MUTE**：当前 718 固件不下发，主控按本地音量配置播放即可。

参考播放实现参数（可按 MCU codec 调整，非协议常量）：

```text
下行 ring：120 ms（6 × 20 ms）
PREFILL：60 ms（3 帧）再起播；40 ms 延时更小，但只剩 1 帧余量，漂移时容易踩低水位
目标水位：40 ms；低水位 20 ms；高水位 60 ms
DMA：3 × 20 ms 描述符（TX/RX 各 20 ms）
时钟漂移补偿：±1000 ppm 分数重采样（按水位增减采样点）
淡入/淡出：5~10 ms 原地包络（不改变数据量和时长）
```

关键注意事项：

1. **播放与录音/AT 解耦**：播放写 DMA 和录音 `read()` 放不同任务，不要让 AT 或录音阻塞播放；
2. **切率/接通空档**：振铃切通话可能出现短暂（参考可达数百 ms）无下行音频空档；主机应输出静音/淡出并标记欠载，不要反复重启 codec；空档结束后重新攒预填充再淡入恢复；
3. **先 ulRate 后有 dl PCM**：硬件 I2S/codec 速率可优先按 `ulRate` 配置，下行先输出静音，收到 PCM 后按源速率播放；
4. **淡出只处理流边界**：ring 空、DTX、切率、停播等边界用淡出避免突变；语音内容中间自带的瞬态/低频“顿”不会被淡出消除；
5. **Codec 开关顺序**：初始化/启停时注意 PA enable、DAC mute 顺序，避免起播/停播 pop；PA 供电和增益按实际硬件配置，高音量下注意模拟链路削波。

### 8.3 上行音频（主控 → EC718）

只有同时满足以下条件，EC718 才接受上行 PCM；否则丢弃并计数 `ulMismatch`：

1. SFDT `type = 2`（AUDIO）；
2. `subType = 0x01`（PCM）；
3. `p0 == 当前 RATE 宣告的 ulRate`（1=8K，2=16K）；
4. PCM 长度严格匹配：`payLoadLen = 324`（8K）或 `644`（16K）；
5. `ulRate != 0`。

推荐主机行为：

- 按 20 ms 节奏产生一帧 PCM，放入独立音频 TX 队列（深度参考 4 帧），由传输任务优先发送；
- EC718 侧有 4 个上行槽（约 80 ms）吸收短时抖动；超过 500 ms 未释放槽会强制回收（`stuck` 应保持 0）；
- 上行不重采样，速率必须严格等于 `ulRate`；本地只有一个采样率时，在本地做 8K↔16K 转换但发送时仍按 `ulRate` 帧长；
- 上行绕过 ETH 流控/XOFF；不要因为 ETH XOFF 停发上行 PCM；
- 若产品只有下行播放、无麦克风，则 `ulRate!=0` 时也可不发送，EC718 会等待/静音。

### 8.4 通话建立/切换时序要点

```text
MO 拨号/等待接通：
  EC718 可能先发 RATE dl=8K/16K, ul=0（回铃/提示音/本地音）
  接通：+COLP 上报，同时 RATE dl=当前速率, ul=当前速率（ul 由 0 → 1/2）
  通话：PCM 20ms 连续/允许 DTX 空档
  挂断：RATE ul=0（随后 dl=0）

MT 来电：
  RING / +CLIP
  振铃期间：EC718 本地铃声（16K，约 1.827 s 循环）
  ATA 接听：接通，RATE ul=当前速率、dl=当前速率
  拒接/挂断：RATE ul=0/dl=0
```

- 音频与 AT/ETH 复用同一个 SFDT 窗口，主机调度应保证音频/AT 不被 ETH 大帧饿死；
- “收到 RATE”不等于“已经有 PCM”，PCM 到来前正常输出静音；
- 8K↔16K 切换需要重新配置本地 I2S/codec，切换时允许丢旧帧，建议先淡出/关闭旧流再重开。

---

## 9. 主控 MCU 软件架构建议

### 9.1 任务/中断划分

```text
SRDY 上升沿 ISR  ──► 置边沿标志 / 通知传输任务（ISR 内不做 SPI/日志）
SPI DMA 完成 ISR ──► 通知传输任务或标记完成
传输任务（最高优先级） ──► 选帧、MRDY/SRDY、DMA 整窗收发、解析帧头、分发队列
AT Worker（独立任务） ──► SendAt 发送/等待响应；执行 ATA/ATD/ATH 等 AT 命令
Call/URC 事件任务 ──► 分发 RING/+CLIP/+COLP/NO CARRIER/RATE/Audio 事件
播放任务 ──► 下行 ring → codec/I2S；每 20 ms 写一块
录音任务 ──► ADC/I2S → PCM → 上行队列；每 20 ms 一帧
```

要求：

- SPI 传输任务不能被网络栈、AT 解析、音频播放阻塞；
- 中断只做最小工作（锁存 SRDY 边沿、通知队列/任务）；
- ETH、AT、下行 ring、上行队列分开；
- 任务优先级参考：SPI 传输 > 音频编解码 > 协议栈 > 普通应用/日志；
- 不要在 SPI 传输任务里大量打日志或频繁 malloc/free，会拖慢窗口。

### 9.2 传输任务等待策略

- 无数据时阻塞在事件/任务通知/队列上，不要忙等；
- 等待必须带超时以满足 XOFF 定时恢复；
- 通话中等待超时取短（参考 5~20 ms），保证音频 20 ms 节奏；
- 从机空闲时 SRDY 不会自动来，主机有 TX 帧时主动发 MRDY；
- 同一时间只能有一个 SPI 窗口在途，不能嵌套传输。

### 9.3 缓冲与内存

- SPI DMA 收发缓冲至少 1600 字节，满足 DMA 对齐要求；
- 跨窗口组装缓冲至少 1600 字节，按绝对偏移拼接；
- payload 最大 1596 字节（1600 - 4）；
- 音频负载较小（≤644 B），建议独立缓冲/队列，不要与 ETH 大帧共享同一队列导致互相阻塞。

---

## 10. 网络栈配置（以 lwIP 为例，可跳过）

| 配置项 | 建议值 | 说明 |
|---|---|---|
| TCP 慢定时器/RTO | `TCP_TMR_INTERVAL=500 ms`、`RTO_TIME=2000` | 4G 上行 RTT 约 40~60 ms，偶发尖峰可接近/超过 500 ms；短 RTO 会误重传把拥塞窗口打回 1 MSS |
| TCP MSS | 1440 | 与窗口/邮箱配置配套 |
| TCP 发送/接收窗口 | 65535 | 无窗口缩放时上限；过小吞吐明显下降 |
| TCP 接收邮箱 | 47 | 约 `WND/MSS + 2` |
| SPI 时钟 | 16 MHz（参考实测） | 16 MHz 已足够吞吐 |

注意：

- 不要默认假设对端支持 SACK；
- 不要靠缩小 TCP 发送缓冲来“降低丢包”；
- 网络栈接收失败才触发主机 XOFF，且必须遵守第 4 章规则；
- 使用其他 TCP/IP 栈时，至少保证：链路 up 后再启动 DHCP，接收拥塞时通知 SFDT 流控，link down 时复位 DHCP/ARP。

---

## 11. 性能与启动时序参考

参考平台：ESP32-S3 + EC718，SPI 16 MHz（EC718 配置 20 MHz）：

| 项目 | 参考结果 |
|---|---|
| 下载 | 约 950~1000 KB/s（FDD，WND 65535） |
| 上传 | 约 500 KB/s（FDD，受运营商上行限制；TDD 约 115 KB/s） |
| 冷启动 | RESET 10 ms + 等待 1 s；AT 初始化约 1.2~2.4 s；SPIC 握手后约 3.4 s 获得 IP（随网络注册波动） |
| 错误 | 良好设计下坏校验/丢帧/超时应为 0 |

```text
0~10 ms      RESET 低
10 ms        RESET 高，等待 ~1000 ms
~1010 ms     开始 SPI/AT 流程
~1.0~1.2 s   EC718 上报 ECRDY，AT 首次成功
~1.2~2.4 s   AT 初始化（CFUN/NETCFG/SIM/CEREG/拨号）
~2.4 s       SPIC NET_INITIAL 完成
~3.4 s       DHCP Got IP
```

---

## 12. 移植步骤与排障

### 12.1 分阶段 bring-up

1. **硬件 + SPI 基础**
   - 接好 SPI（Mode1、8bit、MSB、DMA）、MRDY、SRDY、RESET；
   - 示波器/逻辑分析仪确认 SCLK/CS/MOSI/MISO 时序；
   - 释放 RESET 后能看到从机 SRDY 上升沿；
2. **AT 通道**
   - 组 `type=AT` 帧发送 `AT\r\0`，正确收 `OK`；
   - 验证 768~1600 B 窗口、主机发送 `0xF0` 填充、接收按 `payLoadLen` 截断并忽略随机尾部、校验、跨窗拼接；
   - 跑通 `AT+CFUN=1`、`AT+CPIN?`、`AT+CEREG?`、`AT+ECNETDEVCTL?`；
3. **SPIC + ETH**
   - 发 `NET_INITIAL` 并等 `NET_INITIAL_CMPLT status=0`；
   - 处理 `GEN_STATUS_IND` link up；
   - 绑定网络栈、DHCP 获取 `192.168.10.2`、ping 网关/外网；
4. **AT 通话控制**
   - 配置 URC，测试来电/去电/接听/拒接/挂断；
   - 确认 `RING`、`+CLIP`、`+COLP`、`+CIREGU`、`NO CARRIER`；
5. **音频通道**
   - 按第 8 章验证主控本地播放/录音与 PCM 帧格式、20 ms 节奏、8K/16K 切换；
   - 用真实 VoLTE 验证振铃（16K）、接通（`+COLP` 上报、`RATE ul` 从 0 变为 1/2）、通话、挂断（`RATE ul=0`）；
   - 验证下行空档后的恢复、DTX 静音、8K/16K 切换；
6. **压力/异常**
   - 大文件上下行 + ETH 流控 XOFF/XON；
   - 通话中同时有 AT/ETH/音频；
   - 从机复位（RESET 或掉电）、ECRDY 后重新初始化（当前 ESP32 参考实现未实现 ECRDY 自动重初始化，移植时按 5.1 自行补充）；
   - 主控中途重启（模组未复位）时跳过重复拨号。

### 12.2 常见故障排查表

| 现象 | 可能原因 | 检查点 |
|---|---|---|
| 收不到任何 RX 数据 | 把 SRDY 电平当就绪、没用上升沿、窗口被拆 | 示波器看 SRDY 边沿、CS、SCLK 连续长度；确认 DMA 整窗 |
| 偶发坏帧/丢帧 | 窗口太短拆帧、跨窗未拼接、SCLK 有间隙 | 窗口下限取 768；检查 pendingRx 拼接；确认 DMA |
| 帧头校验失败但数据看似正常 | 位域/字节序错误、填充未忽略 | 按字节解析；检查 h0~h3 公式；payload 只取 payLoadLen |
| AT 能通但上网不通 | 未做 SPIC NET_INITIAL、顺序错、DHCP 未启动 | 握手在 AT 拨号后；检查 CMPLT status=0、GEN_STATUS、DHCP |
| AT 超时/乱码 | ETH 队列阻塞、AT 未独立、URC 混入响应 | AT 独立队列优先、按行分离 URC、结果码后 drain |
| ETH 停顿 | XOFF 后死锁、XOFF 时停时钟、未发 XON 窗口、等待无超时 | 继续 clock 空窗；定时清 XOFF；强制空 ETH 窗发送 XON；等待带超时 |
| 发送失败/从机收不到 | 半双工单工、CS 中途拉高、时钟长度不对 | 全双工 tx/rx 同步；CS 一次窗口；`txNum >= max(len+4, pending, 768)` |
| 音频无声/有杂音 | 速率/长度不匹配、未按 20 ms、播放被 AT 阻塞 | 检查 `RATE`、`p0`、帧长 324/644、上行 `p0==ulRate`、播放任务独立 |
| 通话中听到爆音 | 音频硬件时序/PA mute/供电/缓冲欠载或源瞬态 | 检查 codec 开关顺序、音量/PA、硬件供电；对比原始 PCM 是否自带瞬态 |
| 模组复位后主机异常 | 未处理 ECRDY/旧会话状态残留 | 首次忽略 ECRDY；参考实现未自动处理运行中 ECRDY，需按 5.1 由主控扩展重初始化 |

---

## 13. 参考实现文件（主机侧）

主机侧 ESP32-S3 参考实现（仅作架构/流程参考，不要求移植其 API）：

```text
main/main.cc                         应用入口、网络/通话事件、AT 初始化封装
main/sfdt_modem/sfdt_modem.h/.cc     SFDT 传输引擎、MRDY/SRDY、AT/ETH/SPIC/音频通道
main/sfdt_modem/sfdt_audio.h/.cc     SFDT 音频子头/RATE/CAPS/PCM 处理
main/sfdt_modem/audio_codec.h/.cc    ES8311 播放/录音参考实现（I2S/任务/缓冲/淡入淡出）
main/sfdt_modem/sfdt_pcm_dump.*      可选：下行 PCM 调试抓取
```

移植时可将主机参考实现中协议相关逻辑（帧头、SPIC、音频子头、流控、窗口状态机）移植到目标平台，把 ESP 专用 SPI DMA、GPIO ISR、任务/队列 API 替换为目标 MCU HAL；音频 codec 部分按目标硬件替换。EC718 固件视为黑盒，只按本文描述的外部协议对接。

---

## 14. 版本/协议注意点

- SFDT 全称：**SPI Full Duplex Transfer**；
- 最大帧长 1600 字节（含 4 B 帧头），最大 payload 1596 字节；
- 从机接收单窗口帧要求 `payLoadLen + 4 <= txNum`，发送方向超长会跨窗续发，主机必须支持跨窗重组；
- 推荐窗口下限 768 字节（保证 648 字节的 16K PCM 帧不拆），最大 1600 字节；
- 音频当前只实现 PCM（8K/16K），OPUS/AMR/EVS 为预留类型；
- 当前 718 固件下行只发送 `CAPS` 和 `RATE`，`MUTE`/`VOL` 保留不下发；
- `RATE` 的值统一为：0=无音频/停止，1=8K，2=16K；
- `RATE`/`CAPS` 只在变化时发送，主机中途重启需考虑无法获知当前上行速率；
- 主机接收短帧时不得依赖窗口尾部填充：EC718 发送长度小于 `txNum` 时，多余字节可能是随机值，只能按 `payLoadLen` 读取有效数据；
- `ECRDY` 既是启动就绪指示，也是运行中模组复位检测点；当前 ESP32 参考实现未实现运行中 ECRDY 的自动检测与重初始化，建议主控状态机按需要区分首次初始化和运行中重初始化。
