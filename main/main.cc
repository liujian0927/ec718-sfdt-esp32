#include <esp_log.h>
#include <esp_check.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/event_groups.h>
#include <driver/gpio.h>
#include <atomic>
#include <string>
#include <vector>
#include <set>
#include <map>
#include <memory>
#include <cstdio>
#include <cstring>
#include <esp_heap_caps.h>
#include <esp_netif.h>
#include <esp_pm.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <esp_http_client.h>
#include <esp_timer.h>
#include <esp_crt_bundle.h>
#include "sfdt_modem/sfdt_modem.h"
#include "sfdt_modem/sfdt_pcm_dump.h"
#include "sfdt_modem/audio_codec.h"


// HTTP 测速开关：1 = 执行对应测试，0 = 跳过（测试函数保留，随时可打开）
// 下载测速：GET 拉取 speedtest.bin 统计下行速度
// 当前只跑 HTTP 下载测速
#define USE_HTTP_DOWNLOAD_TEST 0
// 上传测速：流式 POST 上传 2MB 到调试服务器。
// 注意：该服务器在上传结束后会报错（预期行为），只统计上传 2MB 的耗时与速度，
//       响应状态码仅打印、不当作失败。
#define USE_HTTP_UPLOAD_TEST 0
// AT 命令通道测试：通过 SFDT type=AT 帧访问 EC718 AT 引擎（只读命令）
#define USE_AT_COMMAND_TEST 0

// 音频通道测试（SFDT type=2）：走到网络就绪后自动拨号，解析 718 的下行 PCM。
#define USE_AUDIO_TEST 1

// ES8311 codec（放音 + 录音）：
//   1 = 下行 PCM 送 ES8311 DAC 放音，ES8311 ADC 模拟麦克风作上行源
//       （采样率跟随 718 的 RATE：放音 dlRate / 录音 ulRate）
//   0 = 保持原行为（只解析 + PCM dump，可选内置 "1 2 3" 上行）
#define AUDIO_ES8311_ENABLE 1

// 通话上行使能。AUDIO_ES8311_ENABLE=1 时上行源是 ES8311 麦克风。
#define AUDIO_MO_UPLINK 1

// 内置固定人声（"1 2 3"）上行测试：默认关闭（ES8311 麦克风已作为上行源）。
#define AUDIO_FIXED_VOICE_TEST 0

// 下行 PCM 抓取：把 718 发来的 PCM 以带帧头的二进制块通过 USB-Serial-JTAG
// 打给主机，主机侧脚本还原成 WAV，用于人耳试听回铃音 / 对端语音。
#define AUDIO_DOWNLINK_DUMP 0

// MO 自动拨号 / 被动等待 MT：
//   1 = 上电等 IMS 语音就绪（+CIREGU / AT+CIREG?）后自动拨打 AUDIO_MO_DIAL_NUMBER 一次（MO）
//   0 = 不主动拨号，仅被动等待来电（MT）
// MT 流程两种模式下都生效：打印来电号码，响铃 AUDIO_MT_ANSWER_DELAY_MS 后仍在响铃才
// 自动 ATA；等待期间对方挂断则打印“对方已主动挂断”且不接听。
#define AUDIO_MO_DIAL_ENABLE 0
#define AUDIO_MO_DIAL_NUMBER "10000"
#define AUDIO_MT_ANSWER_DELAY_MS 8000

static const char *TAG = "SFDT_DEMO";

// GPIO 配置（ESP32-S3-DevKitC-1 N16R8）
// 不可用：26-32 内部 flash，33-37 Octal PSRAM，19/20 USB，43/44 UART0，
//         0/3/45/46 strapping，48 板载 RGB LED，39-42 JTAG（建议预留）。
static constexpr gpio_num_t RESET_BUTTON_PIN = GPIO_NUM_1;  // 重启按钮引脚（可选）
static constexpr gpio_num_t MODEM_RI_PIN = GPIO_NUM_5;    // EC718 SRDY -> ESP32 input (light-sleep wake source)
static constexpr gpio_num_t MODEM_DTR_PIN = GPIO_NUM_4;   // ESP32 MRDY -> EC718 input

// ---- EC718（4G 模组）复位控制 ----
// 从机复位用 GPIO6。
// GPIO6 拉低 = 从机保持复位；拉高 = 从机开始启动。
// 主机每次重启都硬复位从机，让从机 WAN 侧从干净状态开始（清掉旧 TCP 和 NAT 会话）。
static constexpr gpio_num_t SLAVE_RESET_PIN = GPIO_NUM_6;
// EC718 复位时序：复位脚拉低 10ms，拉高后等待 1000ms，再走 SPI/AT 初始化流程
static constexpr uint32_t SLAVE_RESET_LOW_MS = 10;      // 复位低电平脉宽
static constexpr uint32_t SLAVE_RESET_SETTLE_MS = 1000; // 释放复位后的稳定等待

// app_main 最先调用：把 SLAVE_RESET_PIN 配成输出并拉低，从机在主机整个启动期间保持复位
static void SlaveResetHold() {
    gpio_config_t io_conf = {};
    io_conf.pin_bit_mask = (1ULL << SLAVE_RESET_PIN);
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&io_conf);
    gpio_set_level(SLAVE_RESET_PIN, 0);
    // 复位低脉宽 10ms（EC718 复位脚时序），释放后的 1000ms 稳定等待在
    // SlaveResetRelease() 里完成
    vTaskDelay(pdMS_TO_TICKS(SLAVE_RESET_LOW_MS));
    ESP_LOGI(TAG, "EC718 slave held in reset (GPIO%d low, %lu ms pulse)",
             (int)SLAVE_RESET_PIN, (unsigned long)SLAVE_RESET_LOW_MS);
}

// 4G 流程开始前调用：拉高释放从机复位，等 1000ms 复位延时后立即启动 SPI/AT 流程
// （从机启动期间由 AT 检测重试覆盖，不再固定等 10 秒）
static void SlaveResetRelease() {
    gpio_set_level(SLAVE_RESET_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(SLAVE_RESET_SETTLE_MS));
    ESP_LOGI(TAG, "EC718 slave reset released (GPIO%d high, %lu ms settle), starting SFDT/AT flow",
             (int)SLAVE_RESET_PIN, (unsigned long)SLAVE_RESET_SETTLE_MS);
}

// 4G Modem 全局变量
static std::unique_ptr<SfdtModem> g_modem;

#if AUDIO_DOWNLINK_DUMP
// 下行 PCM 抓取器：把 718 发来的 PCM 通过 USB-Serial-JTAG 以二进制块打给主机。
static SfdtPcmDump g_pcm_dump;
#endif

#if AUDIO_ES8311_ENABLE
// ES8311 codec：下行 PCM 放音 + 麦克风上行采集。
static AudioCodec g_codec;

// Codec 任务每 20 ms 交来一帧麦克风 PCM（已是 718 宣告的 ulRate 和长度），
// 直接投进 SFDT 上行队列；只有 ulRate != 0 时才会真的发出去。
static bool MicUplinkSink(void* ctx, uint16_t hz, const uint8_t* pcm, uint16_t len) {
    (void)ctx;
    if (!g_modem) {
        return false;
    }
    const uint8_t rate =
        (hz == AudioCodec::kRate16k) ? SfdtAudio::kRate16k : SfdtAudio::kRate8k;
    if (!g_modem->AudioSubmitUplinkPcm(rate, pcm, len)) {
        return false;
    }
    g_modem->NotifyTransferTask();
    return true;
}
#endif

// 下行 PCM 分发：dump（可选）+ ES8311 放音（可选）。
static void AudioDownlinkSink(void* ctx, const uint8_t* pcm, uint16_t len, uint8_t rate) {
    (void)ctx;
#if AUDIO_DOWNLINK_DUMP
    g_pcm_dump.WritePcm(pcm, len, rate);
#endif
#if AUDIO_ES8311_ENABLE
    const uint16_t hz = (rate == SfdtAudio::kRate16k) ? AudioCodec::kRate16k :
                        (rate == SfdtAudio::kRate8k)  ? AudioCodec::kRate8k : 0;
    if (hz != 0) {
        g_codec.PushDownlink(pcm, len, hz);
    }
#endif
}

// RATE 事件 sink：dump 标记（可选）。接听/挂断日志由 OnCallEvent 的
// AudioStarted/AudioStopped 事件统一输出。
static void AudioEventSink(void* ctx, uint8_t code, uint8_t rate) {
    (void)ctx;
    (void)rate;
    switch (code) {
        case SfdtAudio::kEvtUplinkOpen:
#if AUDIO_DOWNLINK_DUMP
            // 718 开录音 = 对端已接听，下行从回铃音切换成对端语音。
            g_pcm_dump.WriteMarker(SfdtPcmDump::kMarkerUplinkOpen, rate);
#endif
            break;
        case SfdtAudio::kEvtUplinkClose:
#if AUDIO_DOWNLINK_DUMP
            g_pcm_dump.WriteMarker(SfdtPcmDump::kMarkerUplinkClose, rate);
#endif
            break;
        default:
            break;
    }
}

#if AUDIO_DOWNLINK_DUMP
static void PcmDumpPrintStatsIfDue() {
    static int64_t last_us = 0;
    const int64_t now = esp_timer_get_time();
    if (last_us != 0 && now - last_us < 5 * 1000 * 1000) {
        return;
    }
    last_us = now;
    ESP_LOGI(TAG, "PCM dump: chunks=%lu pcm=%lu B drop=%lu err=%lu",
             (unsigned long)g_pcm_dump.ChunksSent(),
             (unsigned long)g_pcm_dump.BytesSent(),
             (unsigned long)g_pcm_dump.Dropped(),
             (unsigned long)g_pcm_dump.WriteErrors());
}
#endif

/**
 * GPIO1 低电平中断处理函数
 * 触发后立即重启系统
 */
static void IRAM_ATTR gpio_reset_isr_handler(void* arg) {
    // 防风暴自保险：先拔掉本引脚中断再重启，防止电平/快速沿在 esp_restart
    // 执行期间嵌套触发造成中断看门狗复位 (Interrupt wdt timeout)。
    gpio_intr_disable(RESET_BUTTON_PIN);
    // 在中断中直接调用软重启
    esp_restart();
}

/**
 * 初始化重启按钮 GPIO
 * 配置 GPIO1 为低电平触发中断，并支持低功耗唤醒
 */
static void InitResetButton() {
    ESP_LOGI(TAG, "Initializing reset button on GPIO%d...", RESET_BUTTON_PIN);
    
    // 配置 GPIO1 为输入，启用上拉电阻
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << RESET_BUTTON_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,  // 按下(下降沿)触发一次；电平触发在 GPIO 被外部长期拉低时会形成中断风暴
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));
    
    // 添加中断处理
    ESP_ERROR_CHECK(gpio_isr_handler_add(RESET_BUTTON_PIN, gpio_reset_isr_handler, nullptr));
    
    // 配置为低功耗唤醒源（支持 light sleep）
    ESP_ERROR_CHECK(gpio_wakeup_enable(RESET_BUTTON_PIN, GPIO_INTR_LOW_LEVEL));
    ESP_ERROR_CHECK(esp_sleep_enable_gpio_wakeup());
    
    ESP_LOGI(TAG, "Reset button initialized, low level will trigger system restart");
}

// Event bits for 4G network initialization
static constexpr uint32_t kEventNetworkConnected = (1 << 0);
static constexpr uint32_t kEventNetworkError = (1 << 1);

/**
 * 初始化4G网卡并等待网络就绪
 * 使用 event group 等待网络连接或错误事件
 */
static bool Init4GNetwork() {
    ESP_LOGI(TAG, "Initializing 4G Network...");
    
    esp_netif_init();
    esp_event_loop_create_default();
    
    SfdtModem::Config config = {
        .spi_host = SPI2_HOST,
        .sclk_pin = GPIO_NUM_12,  // FSPI(SPI2) IO_MUX 原生 CLK
        .mosi_pin = GPIO_NUM_11,  // FSPI 原生 D -> EC718 SPI0 MOSI input
        .miso_pin = GPIO_NUM_13,  // FSPI 原生 Q <- EC718 SPI0 MISO output
        .cs_pin = GPIO_NUM_10,    // FSPI 原生 CS -> EC718 SPI SS 输入（低有效，硬件自动按事务拉低）
        .mrdy_pin = MODEM_DTR_PIN,
        .srdy_pin = MODEM_RI_PIN,
        .clock_speed_hz = 16000000,
    };
    
    g_modem = std::make_unique<SfdtModem>(config);
    //g_modem->SetDebug(true);  // 2-board joint debug: dump every TX/RX window

    // Create event group for waiting network events
    EventGroupHandle_t network_event_group = xEventGroupCreate();
    if (network_event_group == nullptr) {
        ESP_LOGE(TAG, "Failed to create event group");
        g_modem.reset();
        return false;
    }

    // Set callback to notify event group on network events
    g_modem->SetNetworkEventCallback([network_event_group](SfdtModem::SfdtModemEvent event) {
        ESP_LOGI(TAG, "Network event: %s", SfdtModem::GetNetworkEventName(event));
        
        switch (event) {
            case SfdtModem::SfdtModemEvent::Connected:
                xEventGroupSetBits(network_event_group, kEventNetworkConnected);
                break;
            case SfdtModem::SfdtModemEvent::ErrorInitFailed:
            case SfdtModem::SfdtModemEvent::ErrorNoSim:
                xEventGroupSetBits(network_event_group, kEventNetworkError);
                break;
            case SfdtModem::SfdtModemEvent::Connecting:
            case SfdtModem::SfdtModemEvent::Disconnected:
                // These are informational, no action needed
                break;
        }
    });
    
    esp_err_t ret = g_modem->Start();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start modem: %s", esp_err_to_name(ret));
        vEventGroupDelete(network_event_group);
        g_modem.reset();
        return false;
    }
    
    ESP_LOGI(TAG, "Waiting for network ready...");

    // Wait for either Connected or Error event with 180s timeout
    // (SPIC 握手最长 60s + AT 初始化 SIM 检查 10s + 注册等待 60s + 拨号)
    EventBits_t bits = xEventGroupWaitBits(
        network_event_group,
        kEventNetworkConnected | kEventNetworkError,
        pdTRUE,   // Clear bits on exit
        pdFALSE,  // Wait for any bit (OR)
        pdMS_TO_TICKS(180000)
    );
    
    if (bits & kEventNetworkError) {
        ESP_LOGE(TAG, "Network initialization failed with error");
        g_modem->Stop();
        g_modem.reset();
        return false;
    }
    
    if (!(bits & kEventNetworkConnected)) {
        ESP_LOGE(TAG, "Network connection timeout");
        g_modem->Stop();
        g_modem.reset();
        return false;
    }
    
    ESP_LOGI(TAG, "EC718 SFDT SPI slave netif ready: %p", g_modem->GetNetif());
    ESP_LOGI(TAG, "4G Network ready!");
    return true;
}

#if USE_HTTP_DOWNLOAD_TEST
/**
 * HTTP 客户端下载测试
 * 使用 ESP-IDF 自带的 esp_http_client 下载文件并打印速度
 */
static void TestHttpClientDownload(const char* url) {
    ESP_LOGI(TAG, "===========================================");
    ESP_LOGI(TAG, "=== HTTP Client Download Speed Test ===");
    ESP_LOGI(TAG, "===========================================");
    ESP_LOGI(TAG, "URL: %s", url);

    // Configure HTTP client
    esp_http_client_config_t config = {};
    config.url = url;
    config.timeout_ms = 30000;
    config.crt_bundle_attach = esp_crt_bundle_attach;
    config.buffer_size = 4096;
    config.buffer_size_tx = 1024;

    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == nullptr) {
        ESP_LOGE(TAG, "Failed to initialize HTTP client");
        return;
    }

    // Open connection
    esp_err_t err = esp_http_client_open(client, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open HTTP connection: %s", esp_err_to_name(err));
        esp_http_client_cleanup(client);
        return;
    }

    // Fetch headers
    int content_length = esp_http_client_fetch_headers(client);
    int status_code = esp_http_client_get_status_code(client);
    ESP_LOGI(TAG, "HTTP Status: %d, Content-Length: %d", status_code, content_length);

    if (status_code != 200) {
        ESP_LOGE(TAG, "HTTP request failed with status %d", status_code);
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        return;
    }

    // Allocate read buffer
    static constexpr size_t kReadBufferSize = 20*1024;
    uint8_t* buffer = static_cast<uint8_t*>(malloc(kReadBufferSize));
    if (buffer == nullptr) {
        ESP_LOGE(TAG, "Failed to allocate read buffer");
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        return;
    }

    // Start downloading and measure speed
    int64_t start_time = esp_timer_get_time();
    int64_t last_report_time = start_time;
    size_t total_bytes = 0;
    size_t bytes_since_last_report = 0;
    int read_len;
    bool first_read_reported = false;

    ESP_LOGI(TAG, "Starting download...");

    while ((read_len = esp_http_client_read(client, reinterpret_cast<char*>(buffer), kReadBufferSize)) > 0) {
        if (!first_read_reported) {
            first_read_reported = true;
            ESP_LOGI(TAG, "First read returned %d bytes at %.3f s since download start", read_len,
                     (esp_timer_get_time() - start_time) / 1000000.0f);
        }
        total_bytes += read_len;
        bytes_since_last_report += read_len;

        int64_t now = esp_timer_get_time();
        int64_t elapsed_since_report = now - last_report_time;

        // Report every second
        if (elapsed_since_report >= 1000000) {
            float instant_speed_bytes_per_sec = (bytes_since_last_report * 1000000.0f) / elapsed_since_report;  // bytes/s
            float overall_speed_bytes_per_sec = (total_bytes * 1000000.0f) / (now - start_time);  // bytes/s

            ESP_LOGI(TAG, "Downloaded: %zu bytes (%.1f KB), Instant: %.1f KB/s (%.0f B/s), Average: %.1f KB/s (%.0f B/s)",
                     total_bytes, total_bytes / 1024.0f, 
                     instant_speed_bytes_per_sec / 1024.0f, instant_speed_bytes_per_sec,
                     overall_speed_bytes_per_sec / 1024.0f, overall_speed_bytes_per_sec);

            last_report_time = now;
            bytes_since_last_report = 0;
        }
    }

    int64_t end_time = esp_timer_get_time();
    float elapsed_sec = (end_time - start_time) / 1000000.0f;
    float speed_bytes_per_sec = total_bytes / elapsed_sec;  // bytes/s
    float speed_kb_per_sec = speed_bytes_per_sec / 1024.0f;  // KB/s
    float speed_mb_per_sec = speed_bytes_per_sec / (1024.0f * 1024.0f);  // MB/s

    ESP_LOGI(TAG, "===========================================");
    ESP_LOGI(TAG, "=== Download Complete ===");
    ESP_LOGI(TAG, "===========================================");
    ESP_LOGI(TAG, "Total bytes: %zu (%.2f KB, %.2f MB)", total_bytes, total_bytes / 1024.0f, total_bytes / (1024.0f * 1024.0f));
    ESP_LOGI(TAG, "Time elapsed: %.2f seconds", elapsed_sec);
    ESP_LOGI(TAG, "Average speed: %.0f B/s (%.2f KB/s, %.2f MB/s)", speed_bytes_per_sec, speed_kb_per_sec, speed_mb_per_sec);

    if (read_len < 0) {
        ESP_LOGW(TAG, "Read error occurred at the end: %d", read_len);
    }

    // Cleanup
    free(buffer);
    esp_http_client_close(client);
    esp_http_client_cleanup(client);

    ESP_LOGI(TAG, "HTTP download test completed");
}
#endif

#if USE_HTTP_UPLOAD_TEST
/**
 * HTTP 客户端上传测试
 * 使用 esp_http_client 流式 POST 上传固定大小的数据并打印速度。
 * 流程：open(声明 Content-Length) -> 循环 write 写满 body -> fetch_headers 读响应 -> close。
 * 计时只覆盖 body 写入阶段（第一次 write 前到最后一次 write 后）。
 * 注意：测试服务器在上传结束后会返回错误（预期行为），只记录响应，不当作失败。
 */
static void TestHttpClientUpload(const char* url) {
    ESP_LOGI(TAG, "===========================================");
    ESP_LOGI(TAG, "=== HTTP Client Upload Speed Test ===");
    ESP_LOGI(TAG, "===========================================");
    ESP_LOGI(TAG, "URL: %s", url);

    // 上传总量 2MB
    static constexpr size_t kUploadTotalSize = 2 * 1024 * 1024;

    // Configure HTTP client
    esp_http_client_config_t config = {};
    config.url = url;
    config.timeout_ms = 30000;
    config.crt_bundle_attach = esp_crt_bundle_attach;
    config.buffer_size = 4096;
    config.buffer_size_tx = 1024;

    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == nullptr) {
        ESP_LOGE(TAG, "Failed to initialize HTTP client");
        return;
    }

    // POST 方法 + 二进制内容类型（默认是 GET，必须显式设置）
    esp_http_client_set_method(client, HTTP_METHOD_POST);
    esp_http_client_set_header(client, "Content-Type", "application/octet-stream");

    // Open：连接并发送请求行 + 头（Content-Length = kUploadTotalSize），不发 body
    esp_err_t err = esp_http_client_open(client, static_cast<int>(kUploadTotalSize));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open HTTP connection: %s", esp_err_to_name(err));
        esp_http_client_cleanup(client);
        return;
    }

    // Allocate upload buffer, 8KB 填充固定模式
    static constexpr size_t kChunkSize = 8 * 1024;
    uint8_t* buffer = static_cast<uint8_t*>(malloc(kChunkSize));
    if (buffer == nullptr) {
        ESP_LOGE(TAG, "Failed to allocate upload buffer");
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        return;
    }
    for (size_t i = 0; i < kChunkSize; i++) {
        buffer[i] = static_cast<uint8_t>(i & 0xFF);
    }

    // Start uploading and measure speed (body 写入阶段)
    int64_t start_time = esp_timer_get_time();
    int64_t last_report_time = start_time;
    size_t total_bytes = 0;
    size_t bytes_since_last_report = 0;
    bool write_failed = false;

    ESP_LOGI(TAG, "Starting upload of %zu bytes (%.2f MB)...", kUploadTotalSize, kUploadTotalSize / (1024.0f * 1024.0f));

    while (total_bytes < kUploadTotalSize) {
        size_t to_write = kChunkSize;
        if (total_bytes + to_write > kUploadTotalSize) {
            to_write = kUploadTotalSize - total_bytes;
        }
        // 同步模式：esp_http_client_write 内部循环写满，要么返回 to_write 要么 <=0 报错
        int write_len = esp_http_client_write(client, reinterpret_cast<const char*>(buffer), static_cast<int>(to_write));
        if (write_len <= 0) {
            ESP_LOGE(TAG, "Upload write failed after %zu bytes: %d", total_bytes, write_len);
            write_failed = true;
            break;
        }
        total_bytes += write_len;
        bytes_since_last_report += write_len;

        int64_t now = esp_timer_get_time();
        int64_t elapsed_since_report = now - last_report_time;

        // Report every second
        if (elapsed_since_report >= 1000000) {
            float instant_speed_bytes_per_sec = (bytes_since_last_report * 1000000.0f) / elapsed_since_report;  // bytes/s
            float overall_speed_bytes_per_sec = (total_bytes * 1000000.0f) / (now - start_time);  // bytes/s

            ESP_LOGI(TAG, "Uploaded: %zu bytes (%.1f KB), Instant: %.1f KB/s (%.0f B/s), Average: %.1f KB/s (%.0f B/s)",
                     total_bytes, total_bytes / 1024.0f,
                     instant_speed_bytes_per_sec / 1024.0f, instant_speed_bytes_per_sec,
                     overall_speed_bytes_per_sec / 1024.0f, overall_speed_bytes_per_sec);

            last_report_time = now;
            bytes_since_last_report = 0;
        }
    }

    int64_t end_time = esp_timer_get_time();
    float elapsed_sec = (end_time - start_time) / 1000000.0f;
    float speed_bytes_per_sec = (elapsed_sec > 0.001f) ? (total_bytes / elapsed_sec) : 0.0f;  // bytes/s
    float speed_kb_per_sec = speed_bytes_per_sec / 1024.0f;  // KB/s
    float speed_mb_per_sec = speed_bytes_per_sec / (1024.0f * 1024.0f);  // MB/s

    ESP_LOGI(TAG, "===========================================");
    ESP_LOGI(TAG, "=== Upload Complete ===");
    ESP_LOGI(TAG, "===========================================");
    ESP_LOGI(TAG, "Total bytes: %zu / %zu (%.2f KB, %.2f MB)", total_bytes, kUploadTotalSize,
             total_bytes / 1024.0f, total_bytes / (1024.0f * 1024.0f));
    ESP_LOGI(TAG, "Time elapsed: %.2f seconds", elapsed_sec);
    ESP_LOGI(TAG, "Average speed: %.0f B/s (%.2f KB/s, %.2f MB/s)", speed_bytes_per_sec, speed_kb_per_sec, speed_mb_per_sec);

    if (write_failed) {
        ESP_LOGW(TAG, "Upload incomplete: %zu / %zu bytes sent", total_bytes, kUploadTotalSize);
    }

    // 读响应：服务器上传结束后会报错（预期行为），只记录状态码，不校验、不当作失败
    int64_t hdr_len = esp_http_client_fetch_headers(client);
    int status_code = esp_http_client_get_status_code(client);
    ESP_LOGI(TAG, "Server response after upload: status %d, content length %lld (errors expected and ignored)",
             status_code, (long long)hdr_len);

    // Cleanup
    free(buffer);
    esp_http_client_close(client);
    esp_http_client_cleanup(client);

    ESP_LOGI(TAG, "HTTP upload test completed");
}
#endif

#if USE_AT_COMMAND_TEST
// ============================================================================
// AT 命令通道测试（SFDT type=AT）
// ============================================================================
// 通过 SFDT 帧头新增的 type 字段（0=Ethernet / 1=AT）把 AT 命令发给 EC718。
// AT 引擎，响应以 AT 帧回传。验证链路：SendAt -> TX 队列(type=AT) -> 从机
// atRilAtCmdReq -> 响应逐行回传 -> HandleAtPayload 累积 -> OK/ERROR 判定。
static void TestAtCommands() {
    ESP_LOGI(TAG, "===========================================");
    ESP_LOGI(TAG, "=== AT Command Channel Test (SFDT type=AT) ===");
    ESP_LOGI(TAG, "===========================================");

    if (!g_modem) {
        ESP_LOGE(TAG, "Modem not initialized, skip AT test");
        return;
    }

    // 只发只读命令，避免改动从机状态
    static const char* const kCmds[] = {
        "AT+CGMR",  // 固件版本
        "AT+CGSN",  // IMEI
    };

    for (const char* cmd : kCmds) {
        std::string resp;
        int64_t t0 = esp_timer_get_time();
        esp_err_t ret = g_modem->SendAt(cmd, resp, 3000);
        int64_t dt_ms = (esp_timer_get_time() - t0) / 1000;

        // CR/LF 转义后单行打印，便于日志检索
        std::string flat;
        flat.reserve(resp.size());
        for (char c : resp) {
            switch (c) {
                case '\r': flat += "\\r"; break;
                case '\n': flat += "\\n"; break;
                case '\0': flat += "\\0"; break;
                default:   flat += c;     break;
            }
        }

        ESP_LOGI(TAG, "AT %s -> %s (%lld ms)", cmd, esp_err_to_name(ret), (long long)dt_ms);
        ESP_LOGI(TAG, "  response: %s", flat.c_str());
    }

    ESP_LOGI(TAG, "=== AT Command Channel Test Done ===");
}
#endif

#if USE_AUDIO_TEST
// Flatten AT response CR/LF so it stays on one log line.
static std::string FlattenAtResponse(const std::string& resp) {
    std::string flat;
    flat.reserve(resp.size());
    for (char c : resp) {
        if (c == '\r') {
            flat += "\\r";
        } else if (c == '\n') {
            flat += "\\n";
        } else if (c != '\0') {
            flat += c;
        }
    }
    return flat;
}

static TaskHandle_t g_audio_task = nullptr;

// Call UI state owned by the call-event task.
enum CallUiState : uint8_t {
    kCallUiIdle = 0,
    kCallUiMoDialing = 1,
    kCallUiMtRinging = 2,
    kCallUiInCall = 3,
};
static uint8_t g_call_ui_state = kCallUiIdle;
#if AUDIO_MO_DIAL_ENABLE
static bool g_mo_dial_started = false;
#endif

// MT ring timer and answer flag shared between the call-event task and
// AudioTestTask (always active, independent of AUDIO_MO_DIAL_ENABLE).
static std::atomic<bool> g_mt_ringing{false};
static std::atomic<bool> g_mt_answered{false};
static std::atomic<int64_t> g_mt_ring_start_ms{0};

static void OnCallEvent(const SfdtModem::CallEventData& ev) {
    auto notify_audio = []() {
        if (g_audio_task) {
            xTaskNotifyGive(g_audio_task);
        }
    };

    switch (ev.event) {
        case SfdtModem::CallEvent::ImsRegistered:
            ESP_LOGI(TAG, "call: IMS registered (voice ready), dl=%u ul=%u",
                     (unsigned)ev.dl_rate, (unsigned)ev.ul_rate);
#if AUDIO_MO_DIAL_ENABLE
            if (!g_mo_dial_started && g_modem) {
                ESP_LOGI(TAG, "MO: dialing " AUDIO_MO_DIAL_NUMBER "...");
                g_modem->AudioTraceCallEvent(SfdtAudio::kTraceCiregu, 0);
                esp_err_t er = g_modem->SendAtAsync("ATD" AUDIO_MO_DIAL_NUMBER ";", 5000,
                    [](esp_err_t ret, const std::string& resp) {
                        const std::string flat = FlattenAtResponse(resp);
                        ESP_LOGI(TAG, "MO dial " AUDIO_MO_DIAL_NUMBER " -> %s, response: %s",
                                 esp_err_to_name(ret), flat.c_str());
                        if (ret == ESP_OK && g_modem) {
                            g_modem->AudioTraceCallEvent(SfdtAudio::kTraceDial, 0);
                        }
                    });
                if (er == ESP_OK) {
                    g_mo_dial_started = true;
                    g_call_ui_state = kCallUiMoDialing;
                } else {
                    ESP_LOGE(TAG, "MO dial failed to queue: %s", esp_err_to_name(er));
                }
            }
#else
            ESP_LOGI(TAG, "call: IMS ready, waiting for MT incoming call");
#endif
            break;

        case SfdtModem::CallEvent::ImsUnregistered:
            ESP_LOGW(TAG, "call: IMS not registered / no voice capability");
            break;

        case SfdtModem::CallEvent::IncomingCall:
            g_mt_ring_start_ms.store(esp_timer_get_time() / 1000);
            g_mt_answered.store(false);
            g_mt_ringing.store(true);
            g_call_ui_state = kCallUiMtRinging;
            if (ev.text.empty()) {
                ESP_LOGI(TAG, "MT: incoming call (caller number pending)");
            } else {
                ESP_LOGI(TAG, "MT: incoming call from %s", ev.text.c_str());
            }
            notify_audio();
            break;

        case SfdtModem::CallEvent::CallerNumber:
            ESP_LOGI(TAG, "MT: caller number: %s", ev.text.c_str());
            break;

        case SfdtModem::CallEvent::CallerHangup:
            if (g_call_ui_state == kCallUiMtRinging && !g_mt_answered.load()) {
                ESP_LOGI(TAG, "MT: 对方已主动挂断，不接听");
            } else if (g_call_ui_state != kCallUiIdle) {
                ESP_LOGI(TAG, "MT: call ended (caller hung up)");
            }
            g_mt_ringing.store(false);
            g_mt_answered.store(false);
            g_call_ui_state = kCallUiIdle;
            notify_audio();
            break;

        case SfdtModem::CallEvent::CallConnected:
            if (g_call_ui_state != kCallUiInCall) {
                ESP_LOGI(TAG, "call connected");
            }
            g_call_ui_state = kCallUiInCall;
            g_mt_ringing.store(false);
            g_mt_answered.store(false);
            notify_audio();
            break;

        case SfdtModem::CallEvent::CallEnded:
            if (g_call_ui_state != kCallUiIdle) {
                ESP_LOGI(TAG, "call ended");
            }
            g_call_ui_state = kCallUiIdle;
            g_mt_ringing.store(false);
            g_mt_answered.store(false);
            notify_audio();
            break;

        case SfdtModem::CallEvent::RateChanged:
            // Any RATE change (including dl=16K/ul=none ringback) wakes the
            // audio task so ES8311 opens/closes and follows the rate.
            notify_audio();
            break;

        case SfdtModem::CallEvent::AudioStarted:
            ESP_LOGI(TAG, "call answered (ul=%u dl=%u)",
                     (unsigned)ev.ul_rate, (unsigned)ev.dl_rate);
            g_call_ui_state = kCallUiInCall;
            g_mt_ringing.store(false);
            g_mt_answered.store(false);
            notify_audio();
            break;

        case SfdtModem::CallEvent::AudioStopped:
            if (g_call_ui_state != kCallUiIdle) {
                ESP_LOGI(TAG, "call ended");
            }
            g_call_ui_state = kCallUiIdle;
            g_mt_ringing.store(false);
            g_mt_answered.store(false);
            notify_audio();
            break;
    }
}

// SFDT audio channel test (type=2, PCM only), event-driven:
//  - idle: blocks on a task notification (portMAX_DELAY), no polling
//  - MT ringing: sleeps until the answer deadline / a call event
//  - in call: 20 ms cadence for ES8311 rate updates + stats
static void AudioTestTask(void* arg) {
    (void)arg;
    ESP_LOGI(TAG, "audio test task started (SFDT type=2, PCM, %s)",
#if AUDIO_MO_DIAL_ENABLE
             "MO auto-dial + MT wait"
#else
             "MT passive wait"
#endif
    );
    // Give the SFDT transfer task/SPI engine a moment to start before the first
    // audio frame; otherwise the first few frames fill the 4-slot ring before
    // the transfer task begins popping them (startup txdrop).
    vTaskDelay(pdMS_TO_TICKS(100));

    for (;;) {
        TickType_t wait = portMAX_DELAY;  // idle: block until a call event
        const uint8_t dl = g_modem ? g_modem->AudioDlRate() : SfdtAudio::kRateNone;
        const uint8_t ul = g_modem ? g_modem->AudioUlRate() : SfdtAudio::kRateNone;
        if (g_mt_ringing.load() && !g_mt_answered.load()) {
            const int64_t now_ms = esp_timer_get_time() / 1000;
            const int64_t elapsed = now_ms - g_mt_ring_start_ms.load();
            const int64_t left = static_cast<int64_t>(AUDIO_MT_ANSWER_DELAY_MS) - elapsed;
            wait = pdMS_TO_TICKS(left > 0 ? left : 1);
            if (wait == 0) {
                wait = 1;
            }
        } else if (dl != SfdtAudio::kRateNone || ul != SfdtAudio::kRateNone) {
            wait = pdMS_TO_TICKS(20);  // call active: 20 ms cadence
        }

        ulTaskNotifyTake(pdTRUE, wait);

        if (!g_modem) {
            continue;
        }

        // MT answer timer: answer only if still ringing after the delay.
        if (g_mt_ringing.load() && !g_mt_answered.load()) {
            const int64_t elapsed = esp_timer_get_time() / 1000 - g_mt_ring_start_ms.load();
            if (elapsed >= AUDIO_MT_ANSWER_DELAY_MS && !g_mt_answered.exchange(true)) {
                ESP_LOGI(TAG, "MT: still ringing after %lld ms, sending ATA",
                         (long long)elapsed);
                esp_err_t er = g_modem->SendAtAsync("ATA", 5000,
                    [](esp_err_t ret, const std::string& resp) {
                        const std::string flat = FlattenAtResponse(resp);
                        ESP_LOGI(TAG, "MT: ATA -> %s, response: %s",
                                 esp_err_to_name(ret), flat.c_str());
                    });
                if (er != ESP_OK) {
                    ESP_LOGE(TAG, "MT: failed to queue ATA: %s", esp_err_to_name(er));
                }
            }
        }

#if AUDIO_ES8311_ENABLE
        if (g_codec.Ready()) {
            // 硬件采样率跟随 718 的 RATE：录音时用 ulRate，否则用 dlRate。
            const uint8_t dl_now = g_modem->AudioDlRate();
            const uint8_t ul_now = g_modem->AudioUlRate();
            g_codec.SetRates(
                (dl_now == SfdtAudio::kRate16k) ? AudioCodec::kRate16k :
                (dl_now == SfdtAudio::kRate8k)  ? AudioCodec::kRate8k : 0,
                (ul_now == SfdtAudio::kRate16k) ? AudioCodec::kRate16k :
                (ul_now == SfdtAudio::kRate8k)  ? AudioCodec::kRate8k : 0);
            g_codec.PrintStatsIfDue();
        }
#else
#if AUDIO_FIXED_VOICE_TEST
        if (g_modem->AudioBuildAndSubmitUplinkFrame()) {
            g_modem->NotifyTransferTask();
        }
#endif
#endif
        g_modem->AudioPrintStatsIfDue();
#if AUDIO_DOWNLINK_DUMP
        PcmDumpPrintStatsIfDue();
#endif
    }
}
#endif

extern "C" void app_main(void) {
    // SLAVE_RESET_PIN = EC718 从机复位控制线（拉低复位 / 拉高启动）；GPIO1 归还给重启按钮
    ESP_LOGI(TAG, "SFDT demo starting (ESP32-S3)... GPIO%d = EC718 slave reset, GPIO%d = reset button",
             (int)SLAVE_RESET_PIN, (int)RESET_BUTTON_PIN);

    // 主机一上电就把从机按在复位里（避免复位线浮空窗口期从机自行启动）
    SlaveResetHold();

    gpio_install_isr_service(ESP_INTR_FLAG_LEVEL3 | ESP_INTR_FLAG_IRAM);

    InitResetButton();

    // ========== 4G 模式 ==========
    ESP_LOGI(TAG, "Running in 4G mode");

    // 拉高释放从机复位，等待 1000 ms 稳定后开始 SPI/AT 流程
    SlaveResetRelease();
    
    // 正常 4G 初始化：AT 检测 -> CFUN=1 -> SIM -> 注册 -> 拨号 -> SPIC 握手
    if (!Init4GNetwork()) {
        ESP_LOGE(TAG, "Failed to initialize 4G network");
        return;
    }
#if USE_AUDIO_TEST
    const bool phone_supported = (g_modem && g_modem->IsPhoneSupported());
    if (!phone_supported) {
        ESP_LOGW(TAG, "Modem has no phone/call support (AT+COLP? failed); "
                      "skip audio/call task");
    } else if (g_modem) {
        // Uplink is enabled when a call is up (ulRate != 0 gates the frames).
        g_modem->AudioSetUplinkEnabled(AUDIO_MO_UPLINK);
#if AUDIO_DOWNLINK_DUMP
        // Streaming dump of the downlink PCM (ringback + peer speech).
        if (g_pcm_dump.Init()) {
            ESP_LOGI(TAG, "downlink PCM dump ready");
        }
#endif
        // RATE 事件 sink：dump marker（可选）；接听/挂断日志由 OnCallEvent 输出
        g_modem->AudioSetEvtSink(AudioEventSink, nullptr);
        // 下行 PCM 分发：dump（可选）+ ES8311 放音（可选）
        g_modem->AudioSetPcmSink(AudioDownlinkSink, nullptr);
#if AUDIO_ES8311_ENABLE
        if (g_codec.Init()) {
            g_codec.SetUplinkSink(MicUplinkSink, nullptr);
            g_codec.StartTask();
            g_modem->AudioSetMicUplink(true);
            ESP_LOGI(TAG, "ES8311 enabled: playback + mic uplink (rate follows RATE)");
        } else {
            ESP_LOGE(TAG, "ES8311 init failed; no playback / mic uplink");
            g_modem->AudioSetMicUplink(false);
        }
#endif
    }
#endif

    // esp_pm_config_t pm_config = {
    //     .max_freq_mhz = 240,
    //     .min_freq_mhz = 80,
    //     .light_sleep_enable = true,
    // };
    // ESP_ERROR_CHECK(esp_pm_configure(&pm_config));

    // AT 命令通道测试（SFDT type=AT：AT 帧与以太网帧在同一 SPI 链路上分流）
#if USE_AT_COMMAND_TEST
    TestAtCommands();
#endif
    
#if USE_AUDIO_TEST
    if (phone_supported) {
        // Start the audio task (blocks while idle, 20 ms cadence in call) and
        // then register the MO/MT call-event callback; registering it triggers
        // an AT+CIREG? query so an IMS +CIREGU seen during init is not missed.
        xTaskCreate(AudioTestTask, "audio_test", 4096, nullptr, 10, &g_audio_task);
        if (g_modem) {
            g_modem->SetCallEventCallback(OnCallEvent);
        }
    }
#endif

    // HTTP 下载速度测试
#if USE_HTTP_DOWNLOAD_TEST
    const char* test_url = "http://";
    TestHttpClientDownload(test_url);
#endif

    // HTTP 上传速度测试
#if USE_HTTP_UPLOAD_TEST
    TestHttpClientUpload("http://");
#endif

    // static char buffer[1024];
    // vTaskList(buffer);
    // ESP_LOGI(TAG, "Task list:\n%s", buffer);
    
    ESP_LOGI(TAG, "Free SRAM: %d bytes, minimal SRAM: %d bytes", heap_caps_get_free_size(MALLOC_CAP_INTERNAL), 
        heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
    
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
