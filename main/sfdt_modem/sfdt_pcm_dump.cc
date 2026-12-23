// Copyright 2026
// SPDX-License-Identifier: Apache-2.0

#include "sfdt_pcm_dump.h"

#include <cstring>

#include <driver/usb_serial_jtag.h>
#include <driver/usb_serial_jtag_vfs.h>
#include <esp_log.h>
#include <esp_err.h>
#include <esp_timer.h>

namespace {
constexpr const char* kTag = "SfdtPcmDump";
constexpr uint8_t kMagic0 = 'S';
constexpr uint8_t kMagic1 = 'F';
constexpr uint8_t kMagic2 = 'D';
constexpr uint8_t kMagic3 = 'P';
constexpr uint8_t kTypePcm = 1;

constexpr int kTaskPriority = 5;
constexpr int kTaskStack = 3072;
}  // namespace

bool SfdtPcmDump::Init() {
    if (sb_ != nullptr) {
        return true;
    }

    // The console already owns the USB Serial/JTAG peripheral in ROM mode.
    // Installing the driver and switching the VFS over to it serialises our
    // binary writes with ESP_LOG output through the same TX mutex, so a log
    // line can never be spliced into the middle of a chunk.
    usb_serial_jtag_driver_config_t cfg = {};
    cfg.tx_buffer_size = 4096;
    cfg.rx_buffer_size = 1024;
    esp_err_t err = usb_serial_jtag_driver_install(&cfg);
    if (err == ESP_OK) {
        driver_owned_ = true;
        usb_serial_jtag_vfs_use_driver();    } else if (err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(kTag, "usb_serial_jtag_driver_install failed: %s, dump disabled",
                 esp_err_to_name(err));
        return false;
    }

    sb_ = xStreamBufferCreate(kStreamBufferSize, 1);
    if (sb_ == nullptr) {
        ESP_LOGE(kTag, "Failed to create stream buffer");
        Shutdown();
        return false;
    }

    running_ = true;
    if (xTaskCreate(TaskEntry, "sfdt_pcm_dump", kTaskStack, this, kTaskPriority,
                    &task_) != pdPASS) {
        ESP_LOGE(kTag, "Failed to create dump task");
        running_ = false;
        Shutdown();
        return false;
    }

    ESP_LOGI(kTag, "downlink PCM dump ready (USB-Serial-JTAG, framed binary)");
    return true;
}

void SfdtPcmDump::Deinit() {
    running_ = false;
    if (task_ != nullptr) {
        vTaskDelay(pdMS_TO_TICKS(50));
        task_ = nullptr;
    }
    Shutdown();
}

void SfdtPcmDump::Shutdown() {
    if (sb_ != nullptr) {
        vStreamBufferDelete(sb_);
        sb_ = nullptr;
    }
    if (driver_owned_) {
        usb_serial_jtag_driver_uninstall();
        driver_owned_ = false;
    }
}

void SfdtPcmDump::TaskEntry(void* arg) {
    static_cast<SfdtPcmDump*>(arg)->TaskRun();
    vTaskDelete(nullptr);
}

void SfdtPcmDump::TaskRun() {
    uint8_t buf[2048];
    while (running_) {
        const size_t got = xStreamBufferReceive(sb_, buf, sizeof(buf), pdMS_TO_TICKS(100));
        if (got == 0) {
            continue;
        }
        // usb_serial_jtag_write_bytes takes the driver TX mutex, so it cannot
        // interleave with ESP_LOG output.
        const int written = usb_serial_jtag_write_bytes(buf, got, pdMS_TO_TICKS(500));
        if (written != static_cast<int>(got)) {
            write_errors_++;
        }
    }
}

bool SfdtPcmDump::Enqueue(const uint8_t* payload, uint16_t len, uint8_t type, uint8_t rate) {
    const size_t need = kHeaderSize + len;
    if (sb_ == nullptr || !running_ || need > 1024) {
        return false;
    }
    if (xStreamBufferSpacesAvailable(sb_) < need) {
        dropped_++;
        return false;
    }

    uint8_t frame[kHeaderSize + kMaxPcm];
    frame[0] = kMagic0;
    frame[1] = kMagic1;
    frame[2] = kMagic2;
    frame[3] = kMagic3;
    frame[4] = type;
    frame[5] = rate;
    frame[6] = static_cast<uint8_t>(seq_ & 0xFF);
    frame[7] = static_cast<uint8_t>((seq_ >> 8) & 0xFF);
    frame[8] = static_cast<uint8_t>(len & 0xFF);
    frame[9] = static_cast<uint8_t>((len >> 8) & 0xFF);

    uint32_t sum = 0;
    for (uint16_t i = 0; i < len; i++) {
        frame[kHeaderSize + i] = payload[i];
        sum += payload[i];
    }
    frame[10] = static_cast<uint8_t>(sum & 0xFF);
    frame[11] = static_cast<uint8_t>((sum >> 8) & 0xFF);

    const uint32_t ts_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);
    frame[12] = static_cast<uint8_t>(ts_ms & 0xFF);
    frame[13] = static_cast<uint8_t>((ts_ms >> 8) & 0xFF);
    frame[14] = static_cast<uint8_t>((ts_ms >> 16) & 0xFF);
    frame[15] = static_cast<uint8_t>((ts_ms >> 24) & 0xFF);

    if (xStreamBufferSend(sb_, frame, need, 0) != need) {
        dropped_++;
        return false;
    }

    seq_++;
    chunks_sent_++;
    bytes_sent_ += len;
    return true;
}

void SfdtPcmDump::WritePcm(const uint8_t* pcm, uint16_t len, uint8_t rate) {
    if (pcm == nullptr || len == 0 || len > kMaxPcm) {
        return;
    }
    Enqueue(pcm, len, kTypePcm, rate);
}

void SfdtPcmDump::WriteMarker(uint8_t code, uint8_t rate) {
    // Zero length chunk: the parser only logs the position of the event.
    (void)rate;
    Enqueue(nullptr, 0, 2, code);
}
