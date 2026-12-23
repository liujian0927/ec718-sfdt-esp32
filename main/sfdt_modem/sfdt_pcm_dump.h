// Copyright 2026
// SPDX-License-Identifier: Apache-2.0
//
// Binary PCM dump over the USB-Serial-JTAG console.
//
// The audio test firmware needs to hand the received downlink PCM to the host
// so it can be listened to. The console runs over the ESP32-S3 native USB
// Serial/JTAG, which has enough bandwidth (32 KB/s of PCM is nothing for USB
// FS), so the PCM is streamed as framed binary chunks on the same port as the
// log text. Every chunk carries a magic, a length and a checksum so the host
// parser can resynchronise around interleaved log lines.
//
// Chunk layout (little endian):
//   0..3   'S','F','D','P'
//   4      type        1 = PCM, 2 = event marker
//   5      rate/marker  PCM: 1 = 8 kHz, 2 = 16 kHz / marker: see kMarker*
//   6..7   sequence
//   8..9   payload length (<= 640)
//   10..11 checksum (sum of payload bytes, mod 65536)
//   12..15 arrival timestamp, ms since boot
//   16..   payload
//
// The timestamp lets the host rebuild a WAV with the real timing (gaps where
// the peer sent nothing become silence instead of being time-compressed).

#pragma once

#include <cstddef>
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"

class SfdtPcmDump {
public:
    // Event markers carried in type=2 chunks (field rate/marker).
    static constexpr uint8_t kMarkerUplinkOpen = 1;   // call answered / record on
    static constexpr uint8_t kMarkerUplinkClose = 2;  // call ended / record off
    static constexpr uint8_t kMarkerDownlinkRate = 3; // downlink rate changed

    static constexpr uint16_t kMaxPcm = 640;
    static constexpr size_t kHeaderSize = 16;
    static constexpr size_t kStreamBufferSize = 32 * 1024;

    bool Init();
    void Deinit();

    // Producer side (SPI transfer task): never blocks, drops on overflow.
    void WritePcm(const uint8_t* pcm, uint16_t len, uint8_t rate);
    void WriteMarker(uint8_t code, uint8_t rate);

    // Diagnostics
    uint32_t ChunksSent() const { return chunks_sent_; }
    uint32_t BytesSent() const { return bytes_sent_; }
    uint32_t Dropped() const { return dropped_; }
    uint32_t WriteErrors() const { return write_errors_; }

private:
    static void TaskEntry(void* arg);
    void TaskRun();
    bool Enqueue(const uint8_t* payload, uint16_t len, uint8_t type, uint8_t rate);
    void Shutdown();

    StreamBufferHandle_t sb_ = nullptr;
    TaskHandle_t task_ = nullptr;
    volatile bool running_ = false;
    bool driver_owned_ = false;

    uint16_t seq_ = 0;
    uint32_t chunks_sent_ = 0;
    uint32_t bytes_sent_ = 0;
    uint32_t dropped_ = 0;
    uint32_t write_errors_ = 0;
};
