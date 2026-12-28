// Copyright 2026
// SPDX-License-Identifier: Apache-2.0

#include "audio_codec.h"

#include <cmath>
#include <cstdlib>
#include <cstring>

#include <driver/i2c_master.h>
#include <driver/i2s_std.h>
#include <esp_log.h>
#include <esp_timer.h>

#include "audio_codec_ctrl_if.h"
#include "audio_codec_data_if.h"
#include "audio_codec_gpio_if.h"
#include "audio_codec_if.h"
#include "es8311_codec.h"
#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"
#include "esp_codec_dev_vol.h"

namespace {
constexpr const char* kTag = "AudioCodec";

const char* RateName(uint16_t hz) {
    switch (hz) {
        case 8000: return "8K";
        case 16000: return "16K";
        default: return "0";
    }
}

#if !AUDIO_DRIFT_COMP_ENABLE
inline int16_t Rd16(const uint8_t* p) {
    return static_cast<int16_t>(static_cast<uint16_t>(p[0]) |
                                (static_cast<uint16_t>(p[1]) << 8));
}

// Convert mono s16le 20 ms PCM from `src_rate` to interleaved stereo s16 at
// `dst_rate` (both are 8000/16000, i.e. a fixed 2:1 ratio). Returns the number
// of stereo frames produced (<= 320).
int ConvertToStereo(const uint8_t* src, int src_samples, uint16_t src_rate,
                    uint16_t dst_rate, int16_t* dst) {
    if (src_rate == dst_rate) {
        for (int i = 0; i < src_samples; i++) {
            const int16_t v = Rd16(src + 2 * i);
            dst[2 * i] = v;
            dst[2 * i + 1] = v;
        }
        return src_samples;
    }
    if (src_rate == 8000 && dst_rate == 16000) {
        for (int i = 0; i < src_samples; i++) {
            const int16_t v = Rd16(src + 2 * i);
            dst[4 * i + 0] = v;
            dst[4 * i + 1] = v;
            dst[4 * i + 2] = v;
            dst[4 * i + 3] = v;
        }
        return src_samples * 2;
    }
    if (src_rate == 16000 && dst_rate == 8000) {
        const int n = src_samples / 2;
        for (int i = 0; i < n; i++) {
            const int32_t a = Rd16(src + 4 * i);
            const int32_t b = Rd16(src + 4 * i + 2);
            const int16_t v = static_cast<int16_t>((a + b) / 2);
            dst[2 * i] = v;
            dst[2 * i + 1] = v;
        }
        return n;
    }
    return 0;
}
#endif  // !AUDIO_DRIFT_COMP_ENABLE

#if AUDIO_DRIFT_COMP_ENABLE
int FadeSampleCount(uint16_t hw, int frames_20ms) {
    int n = static_cast<int>(hw) * AUDIO_PLAYBACK_FADE_MS / 1000;
    if (n < 1) {
        n = 1;
    }
    if (n > frames_20ms) {
        n = frames_20ms;
    }
    return n;
}

// Ramp the first AUDIO_PLAYBACK_FADE_MS of an interleaved stereo block from
// 0 to full scale in place (no extra samples/time). Used both for normal
// silence -> PCM recovery.
void ApplyFadeIn(int16_t* pcm, int frames_20ms, uint16_t hw) {
    const int n = FadeSampleCount(hw, frames_20ms);
    if (n <= 1) {
        return;
    }
    const int64_t den = n - 1;
    for (int i = 0; i < n; i++) {
        const int64_t gain = i;
        const int32_t l = pcm[2 * i];
        const int32_t r = pcm[2 * i + 1];
        pcm[2 * i] = static_cast<int16_t>(l * gain / den);
        pcm[2 * i + 1] = static_cast<int16_t>(r * gain / den);
    }
}

// Ramp the last AUDIO_PLAYBACK_FADE_MS of an interleaved stereo block from
// full scale down to exactly 0 in place: used when the ring is drained after
// this block, so the real waveform ends at 0 before the silence blocks.
void ApplyFadeOutTail(int16_t* pcm, int frames_20ms, uint16_t hw) {
    const int n = FadeSampleCount(hw, frames_20ms);
    const int start = frames_20ms - n;
    if (n <= 1) {
        pcm[2 * start] = 0;
        pcm[2 * start + 1] = 0;
        return;
    }
    const int64_t den = n - 1;
    for (int i = 0; i < n; i++) {
        const int idx = start + i;
        const int64_t gain = n - 1 - i;
        const int32_t l = pcm[2 * idx];
        const int32_t r = pcm[2 * idx + 1];
        pcm[2 * idx] = static_cast<int16_t>(l * gain / den);
        pcm[2 * idx + 1] = static_cast<int16_t>(r * gain / den);
    }
}
#endif  // AUDIO_DRIFT_COMP_ENABLE

}  // namespace

bool AudioCodec::Init() {
    if (initialized_) {
        return true;
    }

    // ---- I2C master bus (ES8311 control, 7-bit addr 0x18 / CE = GND) ----
    i2c_master_bus_handle_t bus = nullptr;
    i2c_master_bus_config_t bus_cfg = {};
    bus_cfg.i2c_port = static_cast<i2c_port_num_t>(kI2cPort);
    bus_cfg.sda_io_num = static_cast<gpio_num_t>(kI2cSdaPin);
    bus_cfg.scl_io_num = static_cast<gpio_num_t>(kI2cSclPin);
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.glitch_ignore_cnt = 7;
    bus_cfg.flags.enable_internal_pullup = true;
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &bus);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "i2c_new_master_bus failed: %s", esp_err_to_name(err));
        return false;
    }
    i2c_bus_ = bus;

    // ---- ES8311 codec (analog mic, PA on GPIO21 active high) ----
    audio_codec_i2c_cfg_t i2c_if_cfg = {};
    i2c_if_cfg.port = static_cast<uint8_t>(kI2cPort);
    i2c_if_cfg.addr = ES8311_CODEC_DEFAULT_ADDR;  // 0x30 (8-bit form of 0x18)
    i2c_if_cfg.bus_handle = bus;
    const audio_codec_ctrl_if_t* ctrl_if = audio_codec_new_i2c_ctrl(&i2c_if_cfg);
    if (ctrl_if == nullptr) {
        ESP_LOGE(kTag, "audio_codec_new_i2c_ctrl failed");
        i2c_del_master_bus(bus);
        i2c_bus_ = nullptr;
        return false;
    }
    ctrl_if_ = const_cast<audio_codec_ctrl_if_t*>(ctrl_if);

    const audio_codec_gpio_if_t* gpio_if = audio_codec_new_gpio();
    if (gpio_if == nullptr) {
        ESP_LOGE(kTag, "audio_codec_new_gpio failed");
        audio_codec_delete_ctrl_if(ctrl_if);
        ctrl_if_ = nullptr;
        i2c_del_master_bus(bus);
        i2c_bus_ = nullptr;
        return false;
    }
    gpio_if_ = const_cast<audio_codec_gpio_if_t*>(gpio_if);

    es8311_codec_cfg_t es_cfg = {};
    es_cfg.ctrl_if = ctrl_if;
    es_cfg.gpio_if = gpio_if;
#if AUDIO_CODEC_ENABLE_PLAYBACK && AUDIO_CODEC_ENABLE_RECORD
    constexpr const char* kDirMode = "playback+record";
    es_cfg.codec_mode = ESP_CODEC_DEV_WORK_MODE_BOTH;
#elif AUDIO_CODEC_ENABLE_PLAYBACK
    constexpr const char* kDirMode = "playback-only";
    es_cfg.codec_mode = ESP_CODEC_DEV_WORK_MODE_DAC;
#else
    constexpr const char* kDirMode = "record-only";
    es_cfg.codec_mode = ESP_CODEC_DEV_WORK_MODE_ADC;
#endif
    es_cfg.pa_pin = static_cast<int16_t>(kPaPin);
    es_cfg.pa_reverted = false;   // PA enable is active high
    es_cfg.master_mode = false;   // ESP32 generates MCLK/BCLK/WS
    es_cfg.use_mclk = true;
    es_cfg.digital_mic = false;   // analog microphone on the ES8311 MIC input
    es_cfg.hw_gain.pa_voltage = 3.3f;
    es_cfg.hw_gain.codec_dac_voltage = 3.3f;
    es_cfg.mclk_div = 256;        // 8 kHz -> 2.048 MHz, 16 kHz -> 4.096 MHz
    const audio_codec_if_t* codec_if = es8311_codec_new(&es_cfg);
    if (codec_if == nullptr) {
        ESP_LOGE(kTag, "es8311_codec_new failed (I2C addr 0x18 / CE grounded?)");
        audio_codec_delete_gpio_if(gpio_if);
        gpio_if_ = nullptr;
        audio_codec_delete_ctrl_if(ctrl_if);
        ctrl_if_ = nullptr;
        i2c_del_master_bus(bus);
        i2c_bus_ = nullptr;
        return false;
    }
    codec_if_ = const_cast<audio_codec_if_t*>(codec_if);

    // The I2S channels, data interface and esp_codec_dev handle are created
    // lazily by CreateI2sAndDev() and rebuilt on every rate change, so that one
    // DMA descriptor is always 20 ms at both 8 kHz (160 frames) and 16 kHz
    // (320 frames).
#if AUDIO_DRIFT_COMP_ENABLE
    // Ring buffer starts empty; its rate/capacity are set by the first PCM
    // frame (or RATE flush). Reset consumer state too for a clean Init().
    portENTER_CRITICAL(&ring_mux_);
    ring_w_ = 0;
    ring_r_ = 0;
    ring_count_ = 0;
    ring_cap_ = 0;
    ring_rate_hz_ = 0;
    ring_gen_++;
    portEXIT_CRITICAL(&ring_mux_);
    local_gen_ = ring_gen_;
    local_src_rate_ = 0;
    local_hw_ = 0;
    frac_q24_ = 0;
    primed_ = false;
    drift_dir_ = 0;
    low_confirm_ = 0;
    high_confirm_ = 0;
    fill_avg_q8_ = 0;
    corr_ppm_ = 0;
    play_last_sample_ = 0;
    play_needs_fade_in_ = true;
#else
    pbq_ = xQueueCreate(kPbQueueDepth, sizeof(PbItem));
    if (pbq_ == nullptr) {
        ESP_LOGE(kTag, "playback queue allocation failed");
        audio_codec_delete_codec_if(codec_if);
        codec_if_ = nullptr;
        audio_codec_delete_gpio_if(gpio_if);
        gpio_if_ = nullptr;
        audio_codec_delete_ctrl_if(ctrl_if);
        ctrl_if_ = nullptr;
        i2c_del_master_bus(bus);
        i2c_bus_ = nullptr;
        return false;
    }
#endif

    // Do NOT open the codec here: the call rate is decided by the far end and
    // announced by the EC718 in the first RATE frame (8 kHz for AMR-NB, 16 kHz
    // for AMR-WB). The task creates the I2S channels and opens the codec
    // lazily at exactly that rate.
    target_hw_ = 0;
    active_hw_ = 0;
    dma_frame_hz_ = 0;
    opened_ = false;
    initialized_ = true;

    ESP_LOGI(kTag, "ES8311 ready (idle, waits for first RATE): mode=%s, stereo 16-bit, "
             "vol=%d, mic=%d dB(reg16=0x%02x), PA=GPIO%d(high), I2C %d/%d, "
             "I2S %d/%d/%d/%d/%d, dma_desc=%d",
             kDirMode, kOutVolume, (kMicGainReg16 & 0x07) * 6, kMicGainReg16, kPaPin,
             kI2cSdaPin, kI2cSclPin,
             kI2sMclkPin, kI2sBclkPin, kI2sWsPin, kI2sDoutPin, kI2sDinPin,
             AUDIO_PLAYBACK_DMA_DESC_NUM);
    return true;
}

void AudioCodec::LockControl() {
#if AUDIO_CODEC_ENABLE_RECORD
    if (rec_mux_ != nullptr) {
        xSemaphoreTake(rec_mux_, portMAX_DELAY);
    }
#endif
}

void AudioCodec::UnlockControl() {
#if AUDIO_CODEC_ENABLE_RECORD
    if (rec_mux_ != nullptr) {
        xSemaphoreGive(rec_mux_);
    }
#endif
}

bool AudioCodec::TxSentCallback(i2s_chan_handle_t handle,
                                i2s_event_data_t* event, void* user_data) {
    (void)handle;
    (void)event;
    auto* self = static_cast<AudioCodec*>(user_data);
    BaseType_t woken = pdFALSE;
    if (self != nullptr && self->task_ != nullptr) {
        vTaskNotifyGiveFromISR(self->task_, &woken);
    }
    return woken == pdTRUE;
}

void AudioCodec::CloseCodec() {
    if (opened_ && codec_ != nullptr) {
        const esp_log_level_t saved_level = esp_log_level_get("i2s_common");
        esp_log_level_set("i2s_common", ESP_LOG_NONE);
        esp_codec_dev_close(static_cast<esp_codec_dev_handle_t>(codec_));
        // esp_codec_dev only disables the directions in dev_type. Make sure
        // neither channel stays RUNNING (e.g. record-only helper TX clock).
        if (tx_chan_ != nullptr) {
            (void)i2s_channel_disable(static_cast<i2s_chan_handle_t>(tx_chan_));
        }
        if (rx_chan_ != nullptr) {
            (void)i2s_channel_disable(static_cast<i2s_chan_handle_t>(rx_chan_));
        }
        esp_log_level_set("i2s_common", saved_level);
    }
    opened_ = false;
    active_hw_ = 0;
#if AUDIO_DRIFT_COMP_ENABLE
    play_last_sample_ = 0;
    play_needs_fade_in_ = true;
#endif
}

bool AudioCodec::CreateI2sAndDev(uint16_t hz) {
    if (i2c_bus_ == nullptr || ctrl_if_ == nullptr || gpio_if_ == nullptr ||
        codec_if_ == nullptr) {
        ESP_LOGE(kTag, "CreateI2sAndDev: codec interfaces not initialized");
        return false;
    }
    if (hz != kRate8k && hz != kRate16k) {
        hz = kRate16k;
    }

    // One DMA descriptor must always be 20 ms: 160 stereo frames @ 8 kHz,
    // 320 stereo frames @ 16 kHz (16-bit stereo = 4 bytes/frame).
    const int frames_per_desc =
        (hz == kRate8k) ? (kMaxFrames20ms / 2) : kMaxFrames20ms;

    i2s_chan_handle_t tx = nullptr;
    i2s_chan_handle_t rx = nullptr;
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(
        static_cast<i2s_port_t>(kI2sPort), I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = AUDIO_PLAYBACK_DMA_DESC_NUM;
    chan_cfg.dma_frame_num = frames_per_desc;
    chan_cfg.auto_clear = true;
#if AUDIO_CODEC_ENABLE_RECORD
    // Record enabled: full-duplex pair (RX uses the same MCLK/BCLK/WS).
    esp_err_t err = i2s_new_channel(&chan_cfg, &tx, &rx);
#else
    // Playback only: TX-only channel; no RX DMA / ADC path is created.
    esp_err_t err = i2s_new_channel(&chan_cfg, &tx, nullptr);
#endif
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "i2s_new_channel(%u Hz) failed: %s", (unsigned)hz,
                 esp_err_to_name(err));
        return false;
    }

    i2s_std_config_t std_cfg = {};
    std_cfg.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(hz);
    std_cfg.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
    std_cfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
        I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
    std_cfg.gpio_cfg.mclk = static_cast<gpio_num_t>(kI2sMclkPin);
    std_cfg.gpio_cfg.bclk = static_cast<gpio_num_t>(kI2sBclkPin);
    std_cfg.gpio_cfg.ws = static_cast<gpio_num_t>(kI2sWsPin);
    std_cfg.gpio_cfg.dout = static_cast<gpio_num_t>(kI2sDoutPin);
    std_cfg.gpio_cfg.din = static_cast<gpio_num_t>(kI2sDinPin);
    err = i2s_channel_init_std_mode(tx, &std_cfg);
    if (err == ESP_OK && rx != nullptr) {
        err = i2s_channel_init_std_mode(rx, &std_cfg);
    }
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "i2s_channel_init_std_mode failed: %s", esp_err_to_name(err));
        if (tx != nullptr) i2s_del_channel(tx);
        if (rx != nullptr) i2s_del_channel(rx);
        return false;
    }

#if AUDIO_CODEC_ENABLE_PLAYBACK
    // TX DMA completion ticks the playback task (one 20 ms block per notify).
    i2s_event_callbacks_t tx_cbs = {};
    tx_cbs.on_sent = &AudioCodec::TxSentCallback;
    err = i2s_channel_register_event_callback(tx, &tx_cbs, this);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "i2s_channel_register_event_callback failed: %s",
                 esp_err_to_name(err));
        if (tx != nullptr) i2s_del_channel(tx);
        if (rx != nullptr) i2s_del_channel(rx);
        return false;
    }
#endif

    audio_codec_i2s_cfg_t i2s_if_cfg = {};
    i2s_if_cfg.port = static_cast<uint8_t>(kI2sPort);
    i2s_if_cfg.tx_handle = tx;
    i2s_if_cfg.rx_handle = rx;
    const audio_codec_data_if_t* data_if = audio_codec_new_i2s_data(&i2s_if_cfg);
    if (data_if == nullptr) {
        ESP_LOGE(kTag, "audio_codec_new_i2s_data failed");
        if (tx != nullptr) i2s_del_channel(tx);
        if (rx != nullptr) i2s_del_channel(rx);
        return false;
    }

    esp_codec_dev_cfg_t dev_cfg = {};
#if AUDIO_CODEC_ENABLE_PLAYBACK && AUDIO_CODEC_ENABLE_RECORD
    dev_cfg.dev_type = ESP_CODEC_DEV_TYPE_IN_OUT;
#elif AUDIO_CODEC_ENABLE_PLAYBACK
    dev_cfg.dev_type = ESP_CODEC_DEV_TYPE_OUT;
#else
    dev_cfg.dev_type = ESP_CODEC_DEV_TYPE_IN;
#endif
    dev_cfg.codec_if = static_cast<const audio_codec_if_t*>(codec_if_);
    dev_cfg.data_if = data_if;
    esp_codec_dev_handle_t dev = esp_codec_dev_new(&dev_cfg);
    if (dev == nullptr) {
        ESP_LOGE(kTag, "esp_codec_dev_new failed");
        audio_codec_delete_data_if(data_if);
        if (tx != nullptr) i2s_del_channel(tx);
        if (rx != nullptr) i2s_del_channel(rx);
        return false;
    }

    tx_chan_ = tx;
    rx_chan_ = rx;
    data_if_ = const_cast<audio_codec_data_if_t*>(data_if);
    codec_ = dev;
    dma_frame_hz_ = hz;
    opened_ = false;
    ESP_LOGI(kTag, "I2S channel created @ %s: dma_frame_num=%d (20 ms), "
             "dma_desc_num=%d, tx=%s rx=%s",
             RateName(hz), frames_per_desc, AUDIO_PLAYBACK_DMA_DESC_NUM,
             tx != nullptr ? "on" : "off", rx != nullptr ? "on" : "off");
    return true;
}

void AudioCodec::DestroyI2sAndDev() {
    CloseCodec();
    if (codec_ != nullptr) {
        esp_codec_dev_delete(static_cast<esp_codec_dev_handle_t>(codec_));
        codec_ = nullptr;
    }
    if (data_if_ != nullptr) {
        audio_codec_delete_data_if(
            static_cast<const audio_codec_data_if_t*>(data_if_));
        data_if_ = nullptr;
    }
    if (tx_chan_ != nullptr) {
        i2s_chan_handle_t ch = static_cast<i2s_chan_handle_t>(tx_chan_);
        const esp_err_t err = i2s_del_channel(ch);
        if (err != ESP_OK) {
            ESP_LOGW(kTag, "i2s_del_channel(tx) failed: %s", esp_err_to_name(err));
        }
        tx_chan_ = nullptr;
    }
    if (rx_chan_ != nullptr) {
        i2s_chan_handle_t ch = static_cast<i2s_chan_handle_t>(rx_chan_);
        const esp_err_t err = i2s_del_channel(ch);
        if (err != ESP_OK) {
            ESP_LOGW(kTag, "i2s_del_channel(rx) failed: %s", esp_err_to_name(err));
        }
        rx_chan_ = nullptr;
    }
    dma_frame_hz_ = 0;
    active_hw_ = 0;
    opened_ = false;
}

bool AudioCodec::ApplyCodecRate(uint16_t hz) {
    if (codec_ == nullptr) {
        return false;
    }
    if (hz != kRate8k && hz != kRate16k) {
        hz = kRate16k;
    }
    esp_codec_dev_handle_t dev = static_cast<esp_codec_dev_handle_t>(codec_);

    // The codec-dev I2S glue disables the *paired* channel before re-clocking.
    // Before the first enable (and right after a close) that channel is already
    // disabled, which IDF reports as an ERROR. It is expected here, so mute the
    // i2s_common tag for the duration of this call and restore it afterwards.
    const esp_log_level_t saved_level = esp_log_level_get("i2s_common");
    esp_log_level_set("i2s_common", ESP_LOG_NONE);

    // esp_codec_dev_open() is a no-op when the device is already open, so the
    // rate change has to go through close -> open (close also drops PA and
    // disables the I2S channels, which is required before re-clocking).
    esp_codec_dev_close(dev);
    opened_ = false;
    active_hw_ = 0;

    esp_codec_dev_sample_info_t fs = {};
    fs.bits_per_sample = 16;
    fs.channel = 2;
    fs.channel_mask = 0x03;
    fs.sample_rate = hz;
    fs.mclk_multiple = 256;

    const bool ok = (esp_codec_dev_open(dev, &fs) == ESP_CODEC_DEV_OK);
    if (ok) {
        opened_ = true;
#if AUDIO_CODEC_ENABLE_PLAYBACK
        esp_codec_dev_set_out_vol(dev, kOutVolume);
#endif
#if AUDIO_CODEC_ENABLE_RECORD
        // MIC: use the ES8311 driver default REG16 form (0x2N, bit5 set) and
        // pick the digital boost with the low 3 bits, 6 dB per step. The raw
        // write is needed because esp_codec_dev_set_in_gain() only writes the
        // low 3 bits and would clear bit 5 of the driver default.
        esp_codec_dev_write_reg(dev, 0x16, kMicGainReg16);
#endif
        active_hw_ = hz;
    } else {
        ESP_LOGE(kTag, "esp_codec_dev_open(%u Hz) failed", (unsigned)hz);
        active_hw_ = 0;
    }

    esp_log_level_set("i2s_common", saved_level);
    return ok;
}

void AudioCodec::SetRates(uint16_t dl_hz, uint16_t ul_hz) {
    if (dl_hz != 0 && dl_hz != kRate8k && dl_hz != kRate16k) {
        dl_hz = kRate16k;
    }
    if (ul_hz != 0 && ul_hz != kRate8k && ul_hz != kRate16k) {
        ul_hz = kRate16k;
    }
    const uint16_t old_dl = dl_hz_;
    dl_hz_ = dl_hz;
    ul_hz_ = ul_hz;
#if AUDIO_DRIFT_COMP_ENABLE
    if (dl_hz != old_dl) {
        // Only a downlink rate change starts a new PCM segment: drop stale
        // PCM and reset the resampler/priming state. An uplink-only change
        // (e.g. answer RATE ul 0->16K with same dl rate) keeps playback going.
        portENTER_CRITICAL(&ring_mux_);
        ring_w_ = 0;
        ring_r_ = 0;
        ring_count_ = 0;
        ring_gen_++;
        portEXIT_CRITICAL(&ring_mux_);
    }
#endif

    // Recording active: follow ulRate exactly (the EC718 drops uplink frames
    // whose p0/length do not match it). Otherwise follow the downlink rate.
    // Both zero (idle / call ended) -> 0: the codec task closes the codec.
    uint16_t hw = 0;
    if (ul_hz != 0) {
        hw = ul_hz;
    } else if (dl_hz != 0) {
        hw = dl_hz;
    }
    const uint16_t old_target = target_hw_;
    target_hw_ = hw;
    if (hw != old_target && task_ != nullptr) {
        xTaskNotifyGive(task_);
    }
}

void AudioCodec::PushDownlink(const uint8_t* pcm, uint16_t len, uint16_t sample_rate_hz) {
#if AUDIO_DRIFT_COMP_ENABLE
    if (pcm == nullptr || len == 0 || (len & 1u) || len > 640) {
        return;
    }
    if (sample_rate_hz != kRate8k && sample_rate_hz != kRate16k) {
        return;
    }
    const uint32_t n_in = len / 2;
    portENTER_CRITICAL(&ring_mux_);
    if (ring_rate_hz_ != sample_rate_hz || ring_cap_ == 0) {
        ring_rate_hz_ = sample_rate_hz;
        uint32_t cap = static_cast<uint32_t>(sample_rate_hz) *
                       AUDIO_PLAYBACK_RING_MS / 1000u;
        if (cap == 0 || cap > static_cast<uint32_t>(kRingMaxSamples)) {
            cap = static_cast<uint32_t>(kRingMaxSamples);
        }
        ring_cap_ = cap;
        ring_w_ = 0;
        ring_r_ = 0;
        ring_count_ = 0;
        ring_gen_++;
    }
    const uint32_t cap = ring_cap_;
    uint32_t n = n_in;
    if (n > cap) {
        // Keep only the newest `cap` samples of a huge frame.
        pcm += (n - cap) * 2;
        n = cap;
    }
    const uint32_t free_space = cap - ring_count_;
    if (n > free_space) {
        // Overflow: drop the oldest samples so latency stays bounded.
        const uint32_t drop = n - free_space;
        ring_r_ = (ring_r_ + drop) % cap;
        ring_count_ -= drop;
        pb_drop_++;
    }
    const uint32_t first = (ring_w_ + n <= cap) ? n : (cap - ring_w_);
    if (first > 0) {
        memcpy(&ring_[ring_w_], pcm, first * 2);
    }
    if (n > first) {
        memcpy(&ring_[0], pcm + first * 2, (n - first) * 2);
    }
    ring_w_ = (ring_w_ + n) % cap;
    ring_count_ += n;
    portEXIT_CRITICAL(&ring_mux_);
#else
    if (pbq_ == nullptr || pcm == nullptr || len == 0 || len > 640) {
        return;
    }
    if (sample_rate_hz != kRate8k && sample_rate_hz != kRate16k) {
        return;
    }
    PbItem item = {};
    item.len = len;
    item.rate = sample_rate_hz;
    memcpy(item.pcm, pcm, len);
    if (xQueueSend(pbq_, &item, 0) != pdTRUE) {
        pb_drop_++;
    }
#endif
}

void AudioCodec::StartTask() {
    if (task_ != nullptr || !initialized_) {
        return;
    }
    running_ = true;
    task_exited_ = false;
    rec_task_exited_ = false;
#if AUDIO_CODEC_ENABLE_RECORD
    if (rec_mux_ == nullptr) {
        rec_mux_ = xSemaphoreCreateMutex();
        if (rec_mux_ == nullptr) {
            running_ = false;
            ESP_LOGE(kTag, "failed to create record control mutex");
            return;
        }
    }
#endif
    if (xTaskCreate(TaskEntry, "audio_codec", 4096, this,
                    AUDIO_CODEC_TASK_PRIO, &task_) != pdPASS) {
        running_ = false;
        task_ = nullptr;
        ESP_LOGE(kTag, "failed to start codec task");
        return;
    }
#if AUDIO_CODEC_ENABLE_RECORD
    if (xTaskCreate(RecordTaskEntry, "audio_rec", 4096, this,
                    AUDIO_CODEC_RECORD_TASK_PRIO, &rec_task_) != pdPASS) {
        rec_task_ = nullptr;
        ESP_LOGE(kTag, "failed to start record task");
    }
#endif
}

#if AUDIO_DRIFT_COMP_ENABLE
bool AudioCodec::RenderPlaybackBlock(uint16_t hw, int frames_20ms,
                                     int16_t* out_buf, bool apply_control) {
    static int16_t src_buf[kMaxResampleIn];
    const int out_samples = frames_20ms;
    const uint32_t out_bytes = static_cast<uint32_t>(frames_20ms) * 4;
    memset(out_buf, 0, out_bytes);

    // Snapshot producer-side ring state (short critical section).
    portENTER_CRITICAL(&ring_mux_);
    const uint32_t gen = ring_gen_;
    const uint16_t src_rate = ring_rate_hz_;
    const uint32_t avail = ring_count_;
    portEXIT_CRITICAL(&ring_mux_);

    if (gen != local_gen_ || src_rate != local_src_rate_ || hw != local_hw_) {
        local_gen_ = gen;
        local_src_rate_ = src_rate;
        local_hw_ = hw;
        frac_q24_ = 0;
        primed_ = false;
        drift_dir_ = 0;
        low_confirm_ = 0;
        high_confirm_ = 0;
        fill_avg_q8_ = 0;
        corr_ppm_ = 0;
        // A new ring generation / rate / hardware clock invalidates the old
        // envelope: the next PCM must fade in, and the old post-consume
        // count no longer applies. Keep play_last_sample_ for the one-shot
        // fade-out in PlaybackBlock() when the ring is already dry.
        play_needs_fade_in_ = true;
        play_post_count_ = 0;
    }

    if (src_rate != kRate8k && src_rate != kRate16k) {
        if (apply_control) {
            pb_silence_++;
        }
        return false;
    }

    bool just_primed = false;
    if (apply_control && !primed_) {
        const uint32_t prefill_samples =
            static_cast<uint32_t>(src_rate) * AUDIO_PLAYBACK_PREFILL_MS / 1000u;
        if (avail < prefill_samples) {
            pb_silence_++;
            return false;
        }
        primed_ = true;
        just_primed = true;
        frac_q24_ = 0;
        drift_dir_ = 0;
        low_confirm_ = 0;
        high_confirm_ = 0;
        corr_ppm_ = 0;
    }

    // Use the correction decided from the previous block's post-consume fill.
    int32_t corr = 0;
#if AUDIO_DRIFT_THRESHOLD_MODE
    if (apply_control) {
        corr = static_cast<int32_t>(drift_dir_) * AUDIO_DRIFT_CORR_PPM;
    }
#else
    if (apply_control && !just_primed && fill_avg_q8_ > 0) {
        const int32_t target_q8 = AUDIO_PLAYBACK_TARGET_MS << 8;
        const int32_t err_q8 = fill_avg_q8_ - target_q8;
        int64_t c = (static_cast<int64_t>(err_q8) * AUDIO_DRIFT_CORR_PPM) / target_q8;
        if (c > AUDIO_DRIFT_CORR_PPM) c = AUDIO_DRIFT_CORR_PPM;
        if (c < -AUDIO_DRIFT_CORR_PPM) c = -AUDIO_DRIFT_CORR_PPM;
        corr = static_cast<int32_t>(c);
    }
#endif
    if (corr > 200000) corr = 200000;
    if (corr < -200000) corr = -200000;
    corr_ppm_ = corr;

    const uint64_t nominal_q24 = (static_cast<uint64_t>(src_rate) << 24) / hw;
    int64_t step64 = static_cast<int64_t>(nominal_q24) *
                     (1000000 + corr + AUDIO_DRIFT_TEST_PPM) / 1000000;
    if (step64 <= 0) {
        step64 = static_cast<int64_t>(nominal_q24);
    }
    const uint32_t step_q24 = static_cast<uint32_t>(step64);

    const uint64_t total_q24 = static_cast<uint64_t>(frac_q24_) +
                               static_cast<uint64_t>(out_samples) * step_q24;
    const uint32_t consumed = static_cast<uint32_t>(total_q24 >> 24);

    uint32_t copy_n = 0;
    uint32_t post_count = 0;
    bool changed = false;
    bool underrun = false;
    portENTER_CRITICAL(&ring_mux_);
    if (ring_gen_ != gen || ring_rate_hz_ != src_rate) {
        changed = true;
    } else if (ring_count_ < consumed) {
        // Real underrun: discard any partial (< consumed) leftover so it
        // cannot be prepended to the next PCM segment after a silence gap.
        ring_w_ = 0;
        ring_r_ = 0;
        ring_count_ = 0;
        underrun = true;
    } else {
        const uint32_t count_now = ring_count_;
        copy_n = count_now;
        if (copy_n > static_cast<uint32_t>(kMaxResampleIn)) {
            copy_n = static_cast<uint32_t>(kMaxResampleIn);
        }
        const uint32_t first = (ring_r_ + copy_n <= ring_cap_)
                                   ? copy_n
                                   : (ring_cap_ - ring_r_);
        if (first > 0) {
            memcpy(src_buf, &ring_[ring_r_], first * 2);
        }
        if (copy_n > first) {
            memcpy(src_buf + first, &ring_[0], (copy_n - first) * 2);
        }
        ring_r_ = (ring_r_ + consumed) % ring_cap_;
        ring_count_ -= consumed;
        post_count = ring_count_;
    }
    portEXIT_CRITICAL(&ring_mux_);
    if (underrun) {
        if (apply_control) {
            // Real underrun: output silence, drop back to prefill state.
            pb_underrun_++;
            pb_silence_++;
            primed_ = false;
            frac_q24_ = 0;
            drift_dir_ = 0;
            low_confirm_ = 0;
            high_confirm_ = 0;
            fill_avg_q8_ = 0;
            corr_ppm_ = 0;
            play_post_count_ = 0;
        }
        return false;
    }
    if (changed || copy_n == 0) {
        if (apply_control) {
            pb_silence_++;
        }
        return false;
    }
    if (apply_control) {
        play_post_count_ = post_count;
    }

    // Fractional linear interpolation (Q24 phase, Q15 fraction).
    uint32_t phase = frac_q24_;
    uint32_t ridx = 0;
    const uint32_t last = copy_n - 1;
    for (int k = 0; k < out_samples; ++k) {
        const uint32_t i0 = (ridx < last) ? ridx : last;
        const uint32_t i1 = (ridx + 1 < last) ? (ridx + 1) : last;
        const int32_t a = src_buf[i0];
        const int32_t b = src_buf[i1];
        const int32_t frac15 = static_cast<int32_t>((phase >> 9) & 0x7FFFu);
        const int32_t v = a + (((b - a) * frac15) >> 15);
        out_buf[2 * k] = static_cast<int16_t>(v);
        out_buf[2 * k + 1] = static_cast<int16_t>(v);
        const uint32_t sum = phase + step_q24;
        ridx += (sum >> 24);
        phase = sum & 0x00FFFFFFu;
    }
    frac_q24_ = phase;
    pb_frames_++;

    if (apply_control) {
        // Water level is measured after this block's consumption: with the
        // the ring target is 40 ms after each block.
        const uint32_t fill_ms =
            static_cast<uint32_t>((static_cast<uint64_t>(post_count) * 1000u) / src_rate);
        if (fill_ms < pb_fill_min_ms_) {
            pb_fill_min_ms_ = fill_ms;
        }
        if (fill_ms > pb_fill_max_ms_) {
            pb_fill_max_ms_ = fill_ms;
        }
        const int32_t fill_q8 = static_cast<int32_t>(fill_ms << 8);
        if (just_primed) {
            fill_avg_q8_ = fill_q8;
        } else {
            fill_avg_q8_ += (fill_q8 - fill_avg_q8_) / 64;
        }
        const int32_t avg_q8 = fill_avg_q8_;
        const int32_t low_q8 = AUDIO_PLAYBACK_LOW_MS << 8;
        const int32_t high_q8 = AUDIO_PLAYBACK_HIGH_MS << 8;
        const int32_t target_q8 = AUDIO_PLAYBACK_TARGET_MS << 8;
#if AUDIO_DRIFT_THRESHOLD_MODE
        if (avg_q8 <= low_q8) {
            if (low_confirm_ < 255) low_confirm_++;
            high_confirm_ = 0;
        } else if (avg_q8 >= high_q8) {
            if (high_confirm_ < 255) high_confirm_++;
            low_confirm_ = 0;
        } else {
            low_confirm_ = 0;
            high_confirm_ = 0;
        }
        if (drift_dir_ == 0) {
            if (low_confirm_ >= AUDIO_DRIFT_TRIGGER_CONFIRM) {
                drift_dir_ = -1;  // buffer low: slow playback, refill toward target
            } else if (high_confirm_ >= AUDIO_DRIFT_TRIGGER_CONFIRM) {
                drift_dir_ = 1;   // buffer high: fast playback, drain toward target
            }
        } else if (drift_dir_ < 0) {
            if (avg_q8 >= target_q8) {
                drift_dir_ = 0;
                low_confirm_ = 0;
            }
        } else if (drift_dir_ > 0) {
            if (avg_q8 <= target_q8) {
                drift_dir_ = 0;
                high_confirm_ = 0;
            }
        }
        corr_ppm_ = static_cast<int32_t>(drift_dir_) * AUDIO_DRIFT_CORR_PPM;
        static int8_t dbg_last_dir = -2;
        if (drift_dir_ != dbg_last_dir) {
            ESP_LOGI(kTag, "drift dir -> %d (post=%lu fill=%lu ms avg=%ld ms corr=%ld ppm)",
                     (int)drift_dir_, (unsigned long)post_count,
                     (unsigned long)fill_ms,
                     (long)((fill_avg_q8_ + 128) >> 8), (long)corr_ppm_);
            dbg_last_dir = drift_dir_;
        }
#else
        (void)low_q8;
        (void)high_q8;
        (void)target_q8;
#endif
    }
    return true;
}

void AudioCodec::PlaybackBlock(uint16_t hw, int frames_20ms) {
    static int16_t out_buf[kMaxFrames20ms * 2];
    const uint32_t out_bytes = static_cast<uint32_t>(frames_20ms) * 4;
    const bool ok = RenderPlaybackBlock(hw, frames_20ms, out_buf, true);

    if (ok) {
        if (play_needs_fade_in_) {
            // Silence -> PCM: ramp the first samples up from zero.
            ApplyFadeIn(out_buf, frames_20ms, hw);
            play_needs_fade_in_ = false;
        }
        if (play_post_count_ == 0) {
            // This was the last buffered block: fade the real waveform tail
            // to exactly zero instead of letting it jump straight to 0.
            ApplyFadeOutTail(out_buf, frames_20ms, hw);
            play_needs_fade_in_ = true;
        }
        play_last_sample_ = out_buf[2 * (frames_20ms - 1)];
    } else {
        // Ring dry/silence: output zeros. If the previous block was not
        // already tail-faded (partial/drop path), decay its last sample to 0.
        memset(out_buf, 0, out_bytes);
        const int32_t last = play_last_sample_;
        if (last != 0) {
            const int n = FadeSampleCount(hw, frames_20ms);
            if (n <= 1) {
                play_last_sample_ = 0;
            } else {
                for (int i = 0; i < n; i++) {
                    const int32_t v = static_cast<int32_t>(
                        static_cast<int64_t>(last) * (n - 1 - i) / (n - 1));
                    out_buf[2 * i] = static_cast<int16_t>(v);
                    out_buf[2 * i + 1] = static_cast<int16_t>(v);
                }
                play_last_sample_ = 0;
            }
        }
        play_needs_fade_in_ = true;
    }

    if (esp_codec_dev_write(codec_, out_buf, out_bytes) != ESP_CODEC_DEV_OK) {
        write_errs_++;
    }
}

#endif  // AUDIO_DRIFT_COMP_ENABLE

void AudioCodec::TaskEntry(void* arg) {
    auto* self = static_cast<AudioCodec*>(arg);
    self->TaskRun();
    self->task_exited_ = true;
    vTaskDelete(nullptr);
}

#if AUDIO_CODEC_ENABLE_RECORD
void AudioCodec::RecordTaskEntry(void* arg) {
    auto* self = static_cast<AudioCodec*>(arg);
    self->RecordTaskRun();
    self->rec_task_exited_ = true;
    vTaskDelete(nullptr);
}
#endif

// Playback + codec lifecycle task. Record runs in its own task (RecordTaskRun).
void AudioCodec::TaskRun() {
#if !AUDIO_DRIFT_COMP_ENABLE
    static int16_t out_buf[kMaxFrames20ms * 2];  // 20 ms stereo s16le
    static PbItem item;
#endif

    while (running_) {
        // 1) Follow the SFDT-announced rate (only opens / re-clocks on change).
        const uint16_t want = target_hw_;
        if (want == 0) {
            // Idle (before the first RATE, or after the call ended): keep the
            // codec closed so the PA is off and the mic is not sampled.
            if (active_hw_ != 0 || opened_) {
                LockControl();
                CloseCodec();
                ESP_LOGI(kTag, "codec closed (idle)");
                UnlockControl();
            }
            // Truly idle: block until SetRates() changes target_hw_ (notifies
            // this task) or Deinit() wakes it.
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            continue;
        }
#if AUDIO_DRIFT_COMP_ENABLE
        if (want != active_hw_ || !opened_) {
            const bool first_open = (active_hw_ == 0);
            LockControl();
            if (opened_) {
                CloseCodec();
            }
            if (dma_frame_hz_ != want || codec_ == nullptr || tx_chan_ == nullptr) {
                // First open or rate change: rebuild the I2S channels so that
                // one DMA descriptor is always 20 ms at the negotiated rate
                // (160 frames @ 8 kHz, 320 frames @ 16 kHz).
                DestroyI2sAndDev();
                if (!CreateI2sAndDev(want)) {
                    UnlockControl();
                    vTaskDelay(pdMS_TO_TICKS(50));
                    continue;
                }
            }
            // Fresh open: no TX preload; playback starts once the ring has
            // accumulated AUDIO_PLAYBACK_PREFILL_MS.
            primed_ = false;
            frac_q24_ = 0;
            drift_dir_ = 0;
            low_confirm_ = 0;
            high_confirm_ = 0;
            fill_avg_q8_ = 0;
            corr_ppm_ = 0;
            play_last_sample_ = 0;
            play_needs_fade_in_ = true;
            if (ApplyCodecRate(want)) {
                if (first_open) {
                    ESP_LOGI(kTag, "codec open @ %s (%u Hz)",
                             RateName(active_hw_), (unsigned)active_hw_);
                } else {
                    rate_changes_++;
                    ESP_LOGI(kTag, "codec rate -> %s (%u Hz)",
                             RateName(active_hw_), (unsigned)active_hw_);
                }
#if AUDIO_CODEC_ENABLE_PLAYBACK
                // Drop any TX-sent notifications left from the old channel.
                ulTaskNotifyTake(pdTRUE, 0);
#endif
            } else {
                UnlockControl();
                vTaskDelay(pdMS_TO_TICKS(50));
                continue;
            }
            UnlockControl();
            // Wake the record task only when the codec is actually ready.
            if (rec_task_ != nullptr) {
                xTaskNotifyGive(rec_task_);
            }
        }
#else
        if (want != active_hw_) {
            const bool first_open = (active_hw_ == 0);
            LockControl();
            if (dma_frame_hz_ != want || codec_ == nullptr || tx_chan_ == nullptr) {
                DestroyI2sAndDev();
                if (!CreateI2sAndDev(want)) {
                    UnlockControl();
                    vTaskDelay(pdMS_TO_TICKS(50));
                    continue;
                }
            }
            if (ApplyCodecRate(want)) {
                if (first_open) {
                    ESP_LOGI(kTag, "codec open @ %s (%u Hz)",
                             RateName(active_hw_), (unsigned)active_hw_);
                } else {
                    rate_changes_++;
                    ESP_LOGI(kTag, "codec rate -> %s (%u Hz)",
                             RateName(active_hw_), (unsigned)active_hw_);
                }
#if AUDIO_CODEC_ENABLE_PLAYBACK
                ulTaskNotifyTake(pdTRUE, 0);
#endif
            } else {
                UnlockControl();
                vTaskDelay(pdMS_TO_TICKS(50));
                continue;
            }
            UnlockControl();
            if (rec_task_ != nullptr) {
                xTaskNotifyGive(rec_task_);
            }
        }
#endif

#if AUDIO_CODEC_ENABLE_PLAYBACK
        // Wait for one TX DMA descriptor to finish (20 ms cadence), then render
        // and write exactly one 20 ms block. SetRates()/Deinit() also notify.
        const uint32_t notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
        if (!running_) {
            break;
        }
        if (notified == 0) {
            continue;
        }
        if (target_hw_ != want || active_hw_ != want || !opened_) {
            continue;
        }
        const uint16_t hw = active_hw_;
        const int bytes_20ms = (hw == kRate16k) ? (kMaxFrames20ms * 4) : (kMaxFrames20ms * 2);
        const int frames_20ms = bytes_20ms / 4;

        // 2) Playback 20 ms: one queued downlink frame, or silence to keep the
        // I2S clock running (the EC718 may be silent during DTX).
#if AUDIO_DRIFT_COMP_ENABLE
        PlaybackBlock(hw, frames_20ms);
#else
        int frames = 0;
        if (xQueueReceive(pbq_, &item, 0) == pdTRUE) {
            pb_frames_++;
            frames = ConvertToStereo(item.pcm, item.len / 2, item.rate, hw, out_buf);
        } else {
            pb_silence_++;
        }
        if (frames < frames_20ms) {
            memset(out_buf + frames * 2, 0,
                   static_cast<size_t>(frames_20ms - frames) * 4);
        }
        if (esp_codec_dev_write(codec_, out_buf, bytes_20ms) != ESP_CODEC_DEV_OK) {
            write_errs_++;
        }
#endif
#else
        // Record-only: this task only maintains the codec lifecycle/rate.
        (void)want;
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
#endif
    }
}

#if AUDIO_CODEC_ENABLE_RECORD
// Independent record task: ES8311 ADC -> I2S RX -> SFDT uplink (20 ms cadence).
void AudioCodec::RecordTaskRun() {
    static uint8_t rx_buf[kMaxFrames20ms * 4];   // 20 ms stereo s16le @16 kHz
    static int16_t mono[kMaxFrames20ms];

    while (running_) {
        if (rec_mux_ == nullptr) {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            continue;
        }
        xSemaphoreTake(rec_mux_, portMAX_DELAY);
        const uint16_t hw = active_hw_;
        if (!opened_ || hw == 0 || codec_ == nullptr) {
            // Idle/closed: sleep until TaskRun opens a rate, or Deinit stops us.
            xSemaphoreGive(rec_mux_);
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            continue;
        }
        const int bytes_20ms = (hw == kRate16k) ? (kMaxFrames20ms * 4) : (kMaxFrames20ms * 2);
        const int frames_20ms = bytes_20ms / 4;

        // Capture 20 ms from the ES8311 ADC (blocks until a full frame is in).
        if (esp_codec_dev_read(codec_, rx_buf, bytes_20ms) != ESP_CODEC_DEV_OK) {
            read_errs_++;
            xSemaphoreGive(rec_mux_);
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        mic_frames_++;

        // Always meter the ADC left slot: the 5 s summary reports the peak
        // level in dBFS, which is how the MIC gain is tuned.
        const int16_t* st = reinterpret_cast<const int16_t*>(rx_buf);
        int32_t peak = 0;
        for (int i = 0; i < frames_20ms; i++) {
            const int16_t v = st[2 * i];  // ES8311 ADC data is on the left slot
            mono[i] = v;
            const int32_t a = (v < 0) ? -static_cast<int32_t>(v) : v;
            if (a > peak) {
                peak = a;
            }
        }
        if (peak > mic_peak_) {
            mic_peak_ = peak;
        }
        if (peak >= 32767) {
            mic_clip_++;
        }

        // Uplink only while recording is open and the hardware already runs at
        // exactly that rate (no resampling on the uplink path, ever).
        if (up_sink_ != nullptr && ul_hz_ != 0 && ul_hz_ == hw) {
            const uint16_t mono_bytes = static_cast<uint16_t>(frames_20ms * 2);
            if (up_sink_(up_ctx_, hw, reinterpret_cast<const uint8_t*>(mono), mono_bytes)) {
                mic_sent_++;
            }
        }
        xSemaphoreGive(rec_mux_);
    }
}
#endif  // AUDIO_CODEC_ENABLE_RECORD

void AudioCodec::PrintStatsIfDue() {
    const int64_t now_us = esp_timer_get_time();
    if (last_print_us_ == 0) {
        last_print_us_ = now_us;
        return;
    }
    if (now_us - last_print_us_ < 5 * 1000 * 1000) {
        return;
    }
    last_print_us_ = now_us;
    if (active_hw_ == 0 && dl_hz_ == 0 && ul_hz_ == 0) {
        // Idle: codec closed, nothing to report.
        mic_peak_ = 0;
        return;
    }

    const float peak_dbfs = (mic_peak_ > 0)
                                ? 20.0f * log10f(static_cast<float>(mic_peak_) / 32768.0f)
                                : -100.0f;
#if AUDIO_DRIFT_COMP_ENABLE
    const unsigned long fill_min =
        (pb_fill_min_ms_ == 0xFFFFFFFFu) ? 0 : pb_fill_min_ms_;
    const unsigned long fill_max = pb_fill_max_ms_;
    const long corr_dbg = corr_ppm_;
#else
    const unsigned long fill_min = 0, fill_max = 0;
    const long corr_dbg = 0;
#endif
    ESP_LOGI(kTag,
             "es8311: hw=%s dl=%s ul=%s vol=%d mic=0x%02x | play=%lu drop=%lu silence=%lu under=%lu | "
             "fill=%lu-%lums corr=%ldppm | mic=%lu sent=%lu peak=%.1f dBFS clip=%lu | "
             "hwchg=%lu rdErr=%lu wrErr=%lu",
             RateName(active_hw_), RateName(dl_hz_), RateName(ul_hz_),
             kOutVolume, kMicGainReg16,
             (unsigned long)pb_frames_, (unsigned long)pb_drop_,
             (unsigned long)pb_silence_, (unsigned long)pb_underrun_,
             fill_min, fill_max, corr_dbg,
             (unsigned long)mic_frames_,
             (unsigned long)mic_sent_, (double)peak_dbfs,
             (unsigned long)mic_clip_, (unsigned long)rate_changes_,
             (unsigned long)read_errs_, (unsigned long)write_errs_);
    mic_peak_ = 0;
#if AUDIO_DRIFT_COMP_ENABLE
    pb_fill_min_ms_ = 0xFFFFFFFFu;
    pb_fill_max_ms_ = 0;
#endif
}

void AudioCodec::Deinit() {
    running_ = false;
    if (task_ != nullptr) {
        xTaskNotifyGive(task_);
        for (int i = 0; i < 100 && !task_exited_; ++i) {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        task_ = nullptr;
    }
    if (rec_task_ != nullptr) {
        xTaskNotifyGive(rec_task_);
        for (int i = 0; i < 100 && !rec_task_exited_; ++i) {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        rec_task_ = nullptr;
    }
    DestroyI2sAndDev();
    if (rec_mux_ != nullptr) {
        vSemaphoreDelete(rec_mux_);
        rec_mux_ = nullptr;
    }
    if (pbq_ != nullptr) {
        vQueueDelete(pbq_);
        pbq_ = nullptr;
    }
    if (codec_if_ != nullptr) {
        audio_codec_delete_codec_if(
            static_cast<const audio_codec_if_t*>(codec_if_));
        codec_if_ = nullptr;
    }
    if (gpio_if_ != nullptr) {
        audio_codec_delete_gpio_if(
            static_cast<const audio_codec_gpio_if_t*>(gpio_if_));
        gpio_if_ = nullptr;
    }
    if (ctrl_if_ != nullptr) {
        audio_codec_delete_ctrl_if(
            static_cast<const audio_codec_ctrl_if_t*>(ctrl_if_));
        ctrl_if_ = nullptr;
    }
    if (i2c_bus_ != nullptr) {
        i2c_del_master_bus(static_cast<i2c_master_bus_handle_t>(i2c_bus_));
        i2c_bus_ = nullptr;
    }
    initialized_ = false;
}
