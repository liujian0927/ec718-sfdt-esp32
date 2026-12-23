// Copyright 2026
// SPDX-License-Identifier: Apache-2.0
//
// ES8311 codec glue for the SFDT audio channel.
//
// Playback : SFDT downlink PCM (mono s16le, 20 ms) -> I2S TX -> ES8311 DAC -> PA
// Record   : ES8311 ADC (analog mic) -> I2S RX -> SFDT uplink PCM (20 ms)
//
// The codec/I2S clock is NOT fixed: the SFDT peer announces the call rates with
// RATE(dlRate, ulRate) and the hardware follows them, because the EC718 drops
// any uplink frame whose p0/length does not match the announced ulRate.
//   hw_rate = ul != 0 ? ul : (dl != 0 ? dl : 16 kHz)
// With ul != 0 the hardware runs at exactly ulRate, so the uplink PCM is
// forwarded without any resampling (8 kHz -> 320 B, 16 kHz -> 640 B per 20 ms).
// Only the playback direction is converted when the downlink frame rate differs
// from the hardware rate (8k<->16k, fixed 2:1).

#pragma once

#include <cstdint>

#include <driver/i2s_std.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

// ---------------------------------------------------------------------------
// Direction separation (debug / feature switches)
//   Playback: SFDT downlink -> ring -> I2S TX -> ES8311 DAC -> PA
//   Record  : ES8311 ADC -> I2S RX -> SFDT uplink
// Each direction has its own task. For isolation tests set one to 0:
//   playback only: PLAYBACK=1, RECORD=0 (TX-only I2S, ES8311 DAC mode)
//   record only  : PLAYBACK=0, RECORD=1 (ADC mode, PA off)
// ---------------------------------------------------------------------------
#ifndef AUDIO_CODEC_ENABLE_PLAYBACK
#define AUDIO_CODEC_ENABLE_PLAYBACK 1
#endif
#ifndef AUDIO_CODEC_ENABLE_RECORD
#define AUDIO_CODEC_ENABLE_RECORD   1
#endif
#if !AUDIO_CODEC_ENABLE_PLAYBACK && !AUDIO_CODEC_ENABLE_RECORD
#error "AUDIO_CODEC_ENABLE_PLAYBACK and AUDIO_CODEC_ENABLE_RECORD cannot both be 0"
#endif

// ---------------------------------------------------------------------------
// Downlink playback clock-drift compensation (EC718 20 ms frames vs ESP32 I2S)
// ---------------------------------------------------------------------------
// AUDIO_DRIFT_COMP_ENABLE:
//   0 = disabled: original 8-frame queue behavior (no extra startup delay).
//   1 = enabled: PCM ring buffer + fractional resampling.
// AUDIO_DRIFT_THRESHOLD_MODE:
//   1 = deadband/threshold trigger: interpolate only when the fill leaves the
//       [LOW, HIGH] window, then correct back to TARGET (hysteresis).
//   0 = continuous proportional tracking around TARGET (always resamples).
// Ring capacity below is 6 frames = 120 ms (16 kHz mono ~3.84 KB); sizes are
// in milliseconds of PCM at the current downlink rate.
#define AUDIO_DRIFT_COMP_ENABLE     1
#define AUDIO_DRIFT_THRESHOLD_MODE  1
#define AUDIO_CODEC_TASK_PRIO       20    // > lwIP tcpip(18), < sfdt_xfer(21)
// Record task must be below playback/control: when it releases rec_mux_ it
// must yield to a waiting playback/control task, otherwise the equal-priority
// record loop can reacquire the mutex and starve rate changes / close.
#define AUDIO_CODEC_RECORD_TASK_PRIO 19   // > lwIP tcpip(18), < audio_codec(20)
#define AUDIO_PLAYBACK_DMA_DESC_NUM 3     // TX/RX descriptors: 20 ms each (160/320 fr @8K/16K)
#define AUDIO_PLAYBACK_RING_MS      120   // 6 frames capacity
#define AUDIO_PLAYBACK_TARGET_MS    40    // target fill after each block: 2 frames
#define AUDIO_PLAYBACK_PREFILL_MS   60    // start when ring has 2 frames
#define AUDIO_PLAYBACK_LOW_MS       20    // low trigger: <= 1 frame
#define AUDIO_PLAYBACK_HIGH_MS      60    // high trigger: >= 3 frames
#define AUDIO_PLAYBACK_FADE_MS      10    // fade in/out at underrun/silence transitions
#define AUDIO_DRIFT_CORR_PPM        1000  // correction rate +-0.1% (1000 ppm)
#define AUDIO_DRIFT_TRIGGER_CONFIRM 2     // consecutive 20 ms blocks outside band to trigger
#ifndef AUDIO_DRIFT_TEST_PPM
#define AUDIO_DRIFT_TEST_PPM        0     // TEST ONLY: fake clock drift, 0 = off
#endif

class AudioCodec {
public:
    // Wiring: ESP32-S3-DevKitC-1 <-> ES8311 module
    static constexpr int kI2cPort = 0;
    static constexpr int kI2cSdaPin = 8;
    static constexpr int kI2cSclPin = 9;
    static constexpr int kI2sPort = 0;
    static constexpr int kI2sMclkPin = 14;
    static constexpr int kI2sBclkPin = 15;
    static constexpr int kI2sWsPin = 16;
    static constexpr int kI2sDoutPin = 17;   // ESP32 -> ES8311 SDIN
    static constexpr int kI2sDinPin = 18;    // ES8311 SDOUT -> ESP32
    static constexpr int kPaPin = 21;        // PA enable, active high

    static constexpr uint16_t kRate8k = 8000;
    static constexpr uint16_t kRate16k = 16000;
    static constexpr int kOutVolume = 70;      // 0..100

    // ES8311 MIC digital boost, register 0x16 bits[2:0] (6 dB per step).
    // 0x24 is what the es8311 driver itself programs in es8311_open(): the
    // chip/driver default of 24 dB. The register is written raw because the
    // esp_codec_dev API only writes the low 3 bits and would clear bit 5.
    static constexpr uint8_t kMicGainReg16 = 0x24;   // 24 dB

    bool Init();
    void Deinit();
    void StartTask();
    bool Ready() const { return initialized_; }

    // Transfer task: queue one downlink frame (mono s16le, 20 ms) for playback.
    // Never blocks; counts a drop when the playback ring is full.
    void PushDownlink(const uint8_t* pcm, uint16_t len, uint16_t sample_rate_hz);

    // Audio task (20 ms cadence): current SFDT rates, 0 = no audio/stop.
    // The hardware rate only changes when this value changes.
    void SetRates(uint16_t dl_hz, uint16_t ul_hz);

    // Codec task: deliver one 20 ms mic frame at the current hardware rate.
    using UplinkSink = bool (*)(void* ctx, uint16_t sample_rate_hz,
                                const uint8_t* pcm, uint16_t len);
    void SetUplinkSink(UplinkSink fn, void* ctx) {
        up_sink_ = fn;
        up_ctx_ = ctx;
    }

    void PrintStatsIfDue();

private:
    struct PbItem {
        uint16_t len;    // PCM bytes (mono s16le)
        uint16_t rate;   // 8000 / 16000
        uint8_t pcm[640];
    };

    static constexpr int kPbQueueDepth = 8;
    static constexpr int kMaxFrames20ms = 320;  // 20 ms @ 16 kHz

    static void TaskEntry(void* arg);
    void TaskRun();
    static void RecordTaskEntry(void* arg);
    void RecordTaskRun();
    static bool TxSentCallback(i2s_chan_handle_t handle,
                               i2s_event_data_t* event, void* user_data);
    void LockControl();
    void UnlockControl();
    void CloseCodec();
    bool CreateI2sAndDev(uint16_t hz);
    void DestroyI2sAndDev();
    bool ApplyCodecRate(uint16_t hz);

#if AUDIO_DRIFT_COMP_ENABLE
    void PlaybackBlock(uint16_t hw, int frames_20ms);
    bool RenderPlaybackBlock(uint16_t hw, int frames_20ms, int16_t* out_buf,
                             bool apply_control);

    static constexpr int kRingMaxSamples = 16 * AUDIO_PLAYBACK_RING_MS;
    static constexpr int kMaxResampleIn = kMaxFrames20ms + 192;
    int16_t ring_[kRingMaxSamples] = {};
    uint32_t ring_w_ = 0, ring_r_ = 0, ring_count_ = 0;
    uint32_t ring_cap_ = 0, ring_gen_ = 0;
    uint16_t ring_rate_hz_ = 0;
    portMUX_TYPE ring_mux_ = portMUX_INITIALIZER_UNLOCKED;

    // Consumer (codec task) state.
    uint32_t local_gen_ = 0;
    uint16_t local_src_rate_ = 0, local_hw_ = 0;
    uint32_t frac_q24_ = 0;
    bool primed_ = false;
    int8_t drift_dir_ = 0;      // threshold mode: -1 slow, +1 fast, 0 idle
    uint8_t low_confirm_ = 0;   // consecutive low-block count (debounce)
    uint8_t high_confirm_ = 0;  // consecutive high-block count (debounce)
    int32_t fill_avg_q8_ = 0;   // smoothed fill level (ms << 8)
    int32_t corr_ppm_ = 0;      // current correction used for the last block
    // Output envelope state: smooth the transition between real PCM and the
    // zero-filled blocks used during DTX / underrun so the DAC does not click.
    int16_t play_last_sample_ = 0;       // last sample sent to the TX DMA
    bool play_needs_fade_in_ = true;     // next rendered block starts from 0
    uint32_t play_post_count_ = 0;       // ring samples left after last block
#endif

    void* i2c_bus_ = nullptr;
    void* ctrl_if_ = nullptr;   // audio_codec_ctrl_if_t
    void* gpio_if_ = nullptr;   // audio_codec_gpio_if_t
    void* codec_if_ = nullptr;  // audio_codec_if_t (real ES8311)
    void* data_if_ = nullptr;   // real audio_codec_data_if_t (I2S)
    void* codec_ = nullptr;     // esp_codec_dev_handle_t - recreated with data_if
    void* tx_chan_ = nullptr;   // i2s_chan_handle_t
    void* rx_chan_ = nullptr;
    uint16_t dma_frame_hz_ = 0; // rate the I2S DMA frame count was built for
    bool initialized_ = false;
    QueueHandle_t pbq_ = nullptr;
    TaskHandle_t task_ = nullptr;       // playback + rate/lifecycle control
    TaskHandle_t rec_task_ = nullptr;   // independent record task
    SemaphoreHandle_t rec_mux_ = nullptr; // guards codec lifecycle vs rec read
    volatile bool running_ = false;
    volatile bool task_exited_ = false;
    volatile bool rec_task_exited_ = false;
    bool opened_ = false;      // esp_codec_dev_open() already called

    volatile uint16_t dl_hz_ = 0;
    volatile uint16_t ul_hz_ = 0;
    volatile uint16_t target_hw_ = 0;   // 0 = idle (codec closed)
    uint16_t active_hw_ = 0;

    UplinkSink up_sink_ = nullptr;
    void* up_ctx_ = nullptr;

    // Diagnostics (5 s summary)
    uint32_t pb_frames_ = 0, pb_drop_ = 0, pb_silence_ = 0;
    uint32_t pb_underrun_ = 0;
    uint32_t pb_fill_min_ms_ = 0xFFFFFFFFu, pb_fill_max_ms_ = 0;
    uint32_t mic_frames_ = 0, mic_sent_ = 0, rate_changes_ = 0;
    uint32_t read_errs_ = 0, write_errs_ = 0;
    int32_t mic_peak_ = 0;          // peak |sample| in the current window
    uint32_t mic_clip_ = 0;         // frames hitting full scale
    int64_t last_print_us_ = 0;
};
