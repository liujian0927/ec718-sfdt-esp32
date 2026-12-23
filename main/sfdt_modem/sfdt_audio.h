// Copyright 2026
// SPDX-License-Identifier: Apache-2.0
//
// SFDT audio channel (type=2) for the EC718 SPI slave.
//
// Frame layout: [4B SFDT header][4B audio subheader][PCM]
//   audio subheader: subType, p0, p1, seq
//   PCM: 20 ms, 320 B (8 kHz) or 640 B (16 kHz), 16-bit little endian
//
// What this class does (no codec, protocol/verification only):
//   - downlink: parse RATE / CAPS / MUTE / VOL, validate every PCM frame
//     (length, rate, 20 ms cadence) and hand the PCM to the optional dump sink
//   - uplink:   optional. When enabled, wait for the EC718 to announce an
//     uplink rate via RATE (call connected) and then loop the embedded spoken
//     "1 2 3" sample (sfdt_test_voice.h) at exactly that rate and length.

#pragma once

#include <cstddef>
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

class SfdtAudio {
public:
    static constexpr uint16_t kSubHeaderSize = 4;
    static constexpr uint16_t kPcm8k = 320;   // 20 ms @ 8 kHz, 16-bit
    static constexpr uint16_t kPcm16k = 640;  // 20 ms @ 16 kHz, 16-bit
    static constexpr uint16_t kMaxPcm = kPcm16k;
    static constexpr uint16_t kMaxPayload = kSubHeaderSize + kMaxPcm;  // 644

    // Audio subheader subTypes
    static constexpr uint8_t kSubPcm = 0x01;
    static constexpr uint8_t kSubRate = 0x10;
    static constexpr uint8_t kSubMute = 0x11;
    static constexpr uint8_t kSubVol = 0x12;
    static constexpr uint8_t kSubCaps = 0x13;

    // Rate codes
    static constexpr uint8_t kRateNone = 0;
    static constexpr uint8_t kRate8k = 1;
    static constexpr uint8_t kRate16k = 2;

    // Call-state events reported through the event sink.
    static constexpr uint8_t kEvtUplinkOpen = 1;   // RATE ul: 0 -> rate
    static constexpr uint8_t kEvtUplinkClose = 2;  // RATE ul: rate -> 0
    static constexpr uint8_t kEvtRateChanged = 3;  // RATE dl and/or ul changed

    // MO trace codes for TraceCallEvent(): the caller adds the AT-side events,
    // SfdtAudio adds the audio-side ones (answer / hangup / rate changes).
    static constexpr uint8_t kTraceCiregu = 1;   // +CIREGU call-ready URC seen
    static constexpr uint8_t kTraceDial = 2;     // ATD sent
    static constexpr uint8_t kTraceAnswered = 3; // internal: RATE ul 0 -> rate
    static constexpr uint8_t kTraceHangup = 4;   // internal: RATE ul rate -> 0
    static constexpr uint8_t kTraceDlRate = 5;   // internal: downlink rate change
    static constexpr uint8_t kTraceUlRate = 6;   // internal: uplink rate change

    static constexpr int kTxQueueDepth = 4;   // matches EC718's 4 uplink slots
    static constexpr int kStatsPeriodMs = 5000;

    bool Init();
    void Deinit();

    // Transfer task: parse a type=AUDIO payload (4B subheader + optional PCM).
    void OnFrame(const uint8_t* payload, uint16_t len);

    // Audio task: build one 20 ms uplink frame from the built-in "1 2 3"
    // sample and queue it for TX. Returns false when the uplink is disabled,
    // the EC718 has not announced a rate, or the mic path is selected.
    bool BuildAndSubmitUplinkFrame();

    // Codec task: queue one 20 ms uplink frame captured from the microphone.
    // Only accepted while the uplink is enabled, the EC718 has announced an
    // uplink rate via RATE, and rate/length match that announcement exactly.
    bool SubmitUplinkPcm(uint8_t rate, const uint8_t* pcm, uint16_t len);

    // Transfer task: pop one queued uplink frame. Writes [4B subheader][PCM]
    // into `out` and returns the payload length (subheader + PCM).
    bool PopTx(uint8_t* out, uint16_t* out_len);

    bool HasTxPending() const;
    bool IsActive() const;

    // Current announced rates (SfdtAudio::kRate*, 0 = no audio/stop).
    uint8_t DlRate() const { return dl_rate_; }
    uint8_t UlRate() const { return ul_rate_; }

    // Uplink on/off. Disabled = downlink-only verification (no TX frames).
    void SetUplinkEnabled(bool on) { uplink_enabled_ = on; }
    // Uplink source: true = microphone PCM via SubmitUplinkPcm(), false = the
    // built-in "1 2 3" sample built by BuildAndSubmitUplinkFrame().
    void SetMicUplink(bool on) { mic_uplink_ = on; }

    // Record an MO event for the end-of-call summary (see kTrace*).
    void TraceCallEvent(uint8_t code, uint8_t val);

    // Downlink taps: the PCM sink receives every valid downlink frame, the
    // event sink the call-state changes (uplink opened/closed).
    using PcmSink = void (*)(void* ctx, const uint8_t* pcm, uint16_t len, uint8_t rate);
    using EvtSink = void (*)(void* ctx, uint8_t code, uint8_t rate);
    void SetPcmSink(PcmSink fn, void* ctx) { pcm_sink_ = fn; pcm_sink_ctx_ = ctx; }
    void SetEvtSink(EvtSink fn, void* ctx) { evt_sink_ = fn; evt_sink_ctx_ = ctx; }

    void PrintStatsIfDue();

private:
    struct TxItem {
        uint16_t len;   // PCM bytes
        uint16_t seq;
        uint8_t rate;
        uint8_t rsv;
        uint8_t pcm[kMaxPcm];
    };

    void FillVoicePcm(uint8_t* pcm, uint16_t len, uint8_t rate);
    void PrintStats();
    void PrintCallSummary();
    void RecordTrace(uint8_t code, uint8_t val);

    // MO trace: key call events with timestamps (ms since boot).
    struct TraceEvt {
        uint32_t ms;
        uint8_t code;
        uint8_t val;
    };
    static constexpr int kTraceSlots = 16;
    TraceEvt trace_[kTraceSlots] = {};
    int trace_n_ = 0;

    // Snapshot taken when the call is answered, for the per-call summary.
    bool call_answered_ = false;
    int64_t call_start_us_ = 0;
    uint32_t call_rx_base_ = 0, call_rx320_base_ = 0, call_rx640_base_ = 0;
    uint32_t call_badlen_base_ = 0, call_tx_base_ = 0, call_drop_base_ = 0;

    QueueHandle_t txq_ = nullptr;

    uint8_t dl_rate_ = kRateNone;
    uint8_t ul_rate_ = kRateNone;
    uint16_t caps_ = 0;
    bool muted_ = false;
    uint8_t volume_ = 0;

    uint16_t tx_seq_ = 0;
    bool uplink_enabled_ = false;
    bool mic_uplink_ = false;
    // Playback cursor into the embedded "1 2 3" sample, Q16 source samples so
    // an 8 kHz uplink can decimate from the 16 kHz source.
    uint32_t voice_pos_q16_ = 0;

    // Downlink taps for the PCM dump.
    PcmSink pcm_sink_ = nullptr;
    void* pcm_sink_ctx_ = nullptr;
    EvtSink evt_sink_ = nullptr;
    void* evt_sink_ctx_ = nullptr;

    // Diagnostics
    uint32_t tx_frames_ = 0, tx_drop_ = 0;
    uint32_t rx_frames_ = 0;
    uint32_t rx_bad_len_ = 0, rx_unsupported_ = 0;
    uint32_t rx_320_ = 0, rx_640_ = 0;
    uint32_t rate_frames_ = 0, caps_frames_ = 0;
    uint32_t tx_gap_n_ = 0;
    int64_t tx_gap_sum_us_ = 0;
    int64_t tx_gap_max_us_ = 0;
    int64_t last_tx_us_ = 0;
    uint32_t rx_gap_n_ = 0;
    int64_t rx_gap_sum_us_ = 0;
    int64_t rx_gap_max_us_ = 0;
    int64_t last_rx_us_ = 0;
    int64_t last_print_us_ = 0;
    uint32_t print_tx_ = 0, print_rx_ = 0;
};
