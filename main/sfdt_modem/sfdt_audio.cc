// Copyright 2026
// SPDX-License-Identifier: Apache-2.0

#include "sfdt_audio.h"

#include <cstring>

#include <esp_log.h>
#include <esp_timer.h>

#include "sfdt_test_voice.h"

namespace {
constexpr const char* kTag = "SfdtAudio";

const char* RateName(uint8_t rate) {
    switch (rate) {
        case SfdtAudio::kRate8k: return "8K";
        case SfdtAudio::kRate16k: return "16K";
        default: return "0";
    }
}
}  // namespace

bool SfdtAudio::Init() {
    if (txq_ == nullptr) {
        txq_ = xQueueCreate(kTxQueueDepth, sizeof(TxItem));
        if (txq_ == nullptr) {
            ESP_LOGE(kTag, "Failed to create audio TX queue");
            return false;
        }
    }
    return true;
}

void SfdtAudio::Deinit() {
    if (txq_ != nullptr) {
        vQueueDelete(txq_);
        txq_ = nullptr;
    }
}

bool SfdtAudio::HasTxPending() const {
    return txq_ != nullptr && uxQueueMessagesWaiting(txq_) > 0;
}

bool SfdtAudio::IsActive() const {
    return dl_rate_ != kRateNone || ul_rate_ != kRateNone ||
           tx_frames_ != 0 || rx_frames_ != 0;
}

void SfdtAudio::RecordTrace(uint8_t code, uint8_t val) {
    const uint32_t ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);
    if (trace_n_ >= kTraceSlots) {
        // Keep the newest events; a damaged head is worse than a lost event.
        memmove(&trace_[0], &trace_[1], sizeof(TraceEvt) * (kTraceSlots - 1));
        trace_n_ = kTraceSlots - 1;
    }
    trace_[trace_n_].ms = ms;
    trace_[trace_n_].code = code;
    trace_[trace_n_].val = val;
    trace_n_++;
}

void SfdtAudio::TraceCallEvent(uint8_t code, uint8_t val) {
    if (code == kTraceDial) {
        // A new dial resets the trace and the per-call snapshot.
        trace_n_ = 0;
        call_answered_ = false;
        call_start_us_ = 0;
    }
    RecordTrace(code, val);
}

void SfdtAudio::PrintCallSummary() {
    char trace[320];
    size_t off = 0;
    trace[0] = '\0';
    for (int i = 0; i < trace_n_ && off < sizeof(trace) - 1; i++) {
        const TraceEvt& e = trace_[i];
        const float sec = static_cast<float>(e.ms) / 1000.0f;
        int n = 0;
        switch (e.code) {
            case kTraceCiregu:
                n = snprintf(trace + off, sizeof(trace) - off, "[CIREGU@%.2fs]", sec);
                break;
            case kTraceDial:
                n = snprintf(trace + off, sizeof(trace) - off, "[DIAL@%.2fs]", sec);
                break;
            case kTraceAnswered:
                n = snprintf(trace + off, sizeof(trace) - off, "[ANSWER@%.2fs]", sec);
                break;
            case kTraceHangup:
                n = snprintf(trace + off, sizeof(trace) - off, "[HANGUP@%.2fs]", sec);
                break;
            case kTraceDlRate:
                n = snprintf(trace + off, sizeof(trace) - off, "[DL=%s@%.2fs]",
                             RateName(e.val), sec);
                break;
            case kTraceUlRate:
                n = snprintf(trace + off, sizeof(trace) - off, "[UL=%s@%.2fs]",
                             RateName(e.val), sec);
                break;
            default:
                break;
        }
        if (n > 0) {
            off += static_cast<size_t>(n);
        }
    }

    const float talk_s = call_answered_
                              ? static_cast<float>(esp_timer_get_time() - call_start_us_) / 1e6f
                              : 0.0f;
    const uint32_t rx = rx_frames_ - call_rx_base_;
    const uint32_t rx8 = rx_320_ - call_rx320_base_;
    const uint32_t rx16 = rx_640_ - call_rx640_base_;
    const uint32_t bad = rx_bad_len_ - call_badlen_base_;
    const uint32_t tx = tx_frames_ - call_tx_base_;
    const uint32_t drop = tx_drop_ - call_drop_base_;
    const float gap_avg = rx_gap_n_ ? (float)rx_gap_sum_us_ / rx_gap_n_ / 1000.0f : 0.0f;

    ESP_LOGI(kTag,
             "MO summary: %s | talk=%.1fs dl rx=%lu (640B=%lu 320B=%lu) badlen=%lu "
             "gap avg=%.1f max=%.1f ms | ul tx=%lu drop=%lu",
             trace, talk_s, (unsigned long)rx, (unsigned long)rx16, (unsigned long)rx8,
             (unsigned long)bad, gap_avg, (float)rx_gap_max_us_ / 1000.0f,
             (unsigned long)tx, (unsigned long)drop);
}

void SfdtAudio::FillVoicePcm(uint8_t* pcm, uint16_t len, uint8_t rate) {
    // The embedded sample is 16 kHz / 16-bit / mono in native little endian,
    // which is exactly the 640 B uplink format, so use memcpy for that case.
    const uint32_t samples = static_cast<uint32_t>(len) / 2u;
    if (rate == kRate16k && kVoice123SampleRate == 16000u) {
        const uint32_t n = kVoice123SampleCount;
        uint32_t start = voice_pos_q16_ >> 16;
        if (start >= n) {
            start = 0;
        }
        uint32_t first = samples;
        if (start + samples > n) {
            first = n - start;
        }
        memcpy(pcm, &kVoice123Pcm[start], first * 2u);
        if (first < samples) {
            memcpy(pcm + first * 2u, kVoice123Pcm, (samples - first) * 2u);
        }
        voice_pos_q16_ = ((start + samples) % n) << 16;
        return;
    }

    // 8 kHz uplink: decimate the 16 kHz source (Q16 phase accumulator).
    const uint32_t adv = (kVoice123SampleRate << 16) / (rate == kRate8k ? 8000u : kVoice123SampleRate);
    const uint32_t wrap = kVoice123SampleCount << 16;
    for (uint32_t i = 0; i < samples; i++) {
        const int16_t v = kVoice123Pcm[voice_pos_q16_ >> 16];
        pcm[2 * i] = static_cast<uint8_t>(v & 0xFF);
        pcm[2 * i + 1] = static_cast<uint8_t>((v >> 8) & 0xFF);
        voice_pos_q16_ += adv;
        if (voice_pos_q16_ >= wrap) {
            voice_pos_q16_ -= wrap;
        }
    }
}

bool SfdtAudio::BuildAndSubmitUplinkFrame() {
    if (txq_ == nullptr || !uplink_enabled_ || mic_uplink_) {
        return false;
    }

    // Only transmit once the EC718 announced an uplink rate, i.e. the call is
    // connected and its record path is running. The rate and the frame length
    // must follow that announcement exactly (p0 == ulRate on the wire).
    if (ul_rate_ == kRateNone) {
        return false;
    }
    const uint8_t rate = ul_rate_;

    TxItem item = {};
    item.len = (rate == kRate16k) ? kPcm16k : kPcm8k;
    item.rate = rate;
    item.seq = tx_seq_++;
    FillVoicePcm(item.pcm, item.len, item.rate);

    const int64_t now_us = esp_timer_get_time();
    if (last_tx_us_ != 0) {
        const int64_t gap = now_us - last_tx_us_;
        if (gap > 0) {
            tx_gap_sum_us_ += gap;
            tx_gap_n_++;
            if (gap > tx_gap_max_us_) {
                tx_gap_max_us_ = gap;
            }
        }
    }
    last_tx_us_ = now_us;

    if (xQueueSend(txq_, &item, 0) != pdTRUE) {
        tx_drop_++;
        return true;
    }
    tx_frames_++;
    return true;
}

bool SfdtAudio::SubmitUplinkPcm(uint8_t rate, const uint8_t* pcm, uint16_t len) {
    if (txq_ == nullptr || !uplink_enabled_ || pcm == nullptr) {
        return false;
    }
    // Uplink must match the EC718's announced rate and 20 ms frame length,
    // otherwise the slave drops the frame (ulMismatch).
    if (ul_rate_ == kRateNone || rate != ul_rate_) {
        return false;
    }
    const uint16_t expect = (rate == kRate16k) ? kPcm16k : kPcm8k;
    if (len != expect) {
        return false;
    }

    TxItem item = {};
    item.len = len;
    item.rate = rate;
    item.seq = tx_seq_++;
    memcpy(item.pcm, pcm, len);

    const int64_t now_us = esp_timer_get_time();
    if (last_tx_us_ != 0) {
        const int64_t gap = now_us - last_tx_us_;
        if (gap > 0) {
            tx_gap_sum_us_ += gap;
            tx_gap_n_++;
            if (gap > tx_gap_max_us_) {
                tx_gap_max_us_ = gap;
            }
        }
    }
    last_tx_us_ = now_us;

    if (xQueueSend(txq_, &item, 0) != pdTRUE) {
        tx_drop_++;
        return false;
    }
    tx_frames_++;
    return true;
}

bool SfdtAudio::PopTx(uint8_t* out, uint16_t* out_len) {
    if (txq_ == nullptr || out == nullptr || out_len == nullptr) {
        return false;
    }
    TxItem item = {};
    if (xQueueReceive(txq_, &item, 0) != pdTRUE) {
        return false;
    }
    out[0] = kSubPcm;
    out[1] = item.rate;
    out[2] = 0;
    out[3] = static_cast<uint8_t>(item.seq & 0xFF);
    memcpy(out + kSubHeaderSize, item.pcm, item.len);
    *out_len = static_cast<uint16_t>(kSubHeaderSize + item.len);
    return true;
}

void SfdtAudio::OnFrame(const uint8_t* payload, uint16_t len) {
    if (payload == nullptr) {
        return;
    }
    if (len < kSubHeaderSize) {
        rx_bad_len_++;
        return;
    }

    const uint8_t sub = payload[0];
    const uint8_t p0 = payload[1];
    const uint8_t p1 = payload[2];

    if (sub == kSubRate) {
        const uint8_t old_dl = dl_rate_;
        const uint8_t old_ul = ul_rate_;
        if (dl_rate_ != p0 || ul_rate_ != p1) {
            ESP_LOGI(kTag, "RATE dl=%s ul=%s", RateName(p0), RateName(p1));
        }
        if (p0 != dl_rate_) {
            RecordTrace(kTraceDlRate, p0);
        }
        if (p1 != ul_rate_) {
            // Uplink (re)opened/closed or rate changed: drop any old-rate
            // frames still waiting in the uplink ring.
            if (txq_ != nullptr) {
                xQueueReset(txq_);
            }
            // Uplink (re)opened or closed: restart the spoken sample from its
            // first syllable so the peer hears "1 2 3" from the start.
            voice_pos_q16_ = 0;
            if (p1 != kRateNone) {
                // Recording started on the EC718 = the call was answered.
                RecordTrace(kTraceAnswered, p1);
                RecordTrace(kTraceUlRate, p1);
                call_answered_ = true;
                call_start_us_ = esp_timer_get_time();
                call_rx_base_ = rx_frames_;
                call_rx320_base_ = rx_320_;
                call_rx640_base_ = rx_640_;
                call_badlen_base_ = rx_bad_len_;
                call_tx_base_ = tx_frames_;
                call_drop_base_ = tx_drop_;
                if (uplink_enabled_) {
                    if (mic_uplink_) {
                        ESP_LOGI(kTag, "uplink: mic @ %s (hw follows ulRate)", RateName(p1));
                    } else {
                        ESP_LOGI(kTag, "uplink voice: start \"1 2 3\" loop @ %s (%.2f s)",
                                 RateName(p1),
                                 (double)kVoice123SampleCount / (double)kVoice123SampleRate);
                    }
                }
            } else {
                // Recording stopped = the call ended: dump the MO trace.
                RecordTrace(kTraceHangup, 0);
                RecordTrace(kTraceUlRate, kRateNone);
                if (call_answered_) {
                    PrintCallSummary();
                    call_answered_ = false;
                }
            }
        }
        dl_rate_ = p0;
        ul_rate_ = p1;
        rate_frames_++;

        // Downlink dump markers: the uplink rate flipping on/off is the exact
        // "call answered" / "call ended" instant, which lets the host split
        // the dump into ringback and speech.
        if (evt_sink_ != nullptr) {
            if (p1 != old_ul) {
                evt_sink_(evt_sink_ctx_, p1 != kRateNone ? kEvtUplinkOpen : kEvtUplinkClose, p1);
            }
            if (p0 != old_dl || p1 != old_ul) {
                evt_sink_(evt_sink_ctx_, kEvtRateChanged, p1);
            }
        }
        return;
    }
    if (sub == kSubCaps) {
        caps_ = static_cast<uint16_t>(p0 | (p1 << 8));
        caps_frames_++;
        ESP_LOGI(kTag, "CAPS codec=0x%02x rate=0x%02x", p0, p1);
        return;
    }
    if (sub == kSubMute) {
        muted_ = (p0 != 0);
        return;
    }
    if (sub == kSubVol) {
        volume_ = p0;
        return;
    }
    if (sub != kSubPcm) {
        rx_unsupported_++;
        return;
    }

    const uint16_t pcm_len = static_cast<uint16_t>(len - kSubHeaderSize);
    if (pcm_len != kPcm8k && pcm_len != kPcm16k) {
        rx_bad_len_++;
        return;
    }
    // If the subheader carries an explicit rate, the PCM length must match it.
    if ((p0 == kRate16k && pcm_len != kPcm16k) ||
        (p0 == kRate8k && pcm_len != kPcm8k)) {
        rx_bad_len_++;
        return;
    }

    // Frame rate: trust the subheader, fall back to the frame length (the
    // EC718 may switch AMR-NB/AMR-WB without a preceding RATE frame).
    const uint8_t frame_rate = (p0 == kRate16k) ? kRate16k :
                               (p0 == kRate8k) ? kRate8k :
                               (pcm_len == kPcm16k) ? kRate16k : kRate8k;

    // Downlink tap: hand the PCM to the dump before the statistics so the host
    // always gets the real call audio.
    if (pcm_sink_ != nullptr) {
        pcm_sink_(pcm_sink_ctx_, payload + kSubHeaderSize, pcm_len, frame_rate);
    }

    if (dl_rate_ != frame_rate) {
        ESP_LOGI(kTag, "PCM rate: %s -> %s", RateName(dl_rate_), RateName(frame_rate));
        RecordTrace(kTraceDlRate, frame_rate);
        dl_rate_ = frame_rate;
    }

    const int64_t now_us = esp_timer_get_time();
    if (last_rx_us_ != 0) {
        const int64_t gap = now_us - last_rx_us_;
        if (gap > 0) {
            rx_gap_sum_us_ += gap;
            rx_gap_n_++;
            if (gap > rx_gap_max_us_) {
                rx_gap_max_us_ = gap;
            }
        }
    }
    last_rx_us_ = now_us;
    if (pcm_len == kPcm8k) {
        rx_320_++;
    } else {
        rx_640_++;
    }
    rx_frames_++;
}

void SfdtAudio::PrintStatsIfDue() {
    const int64_t now_us = esp_timer_get_time();
    if (last_print_us_ == 0) {
        last_print_us_ = now_us;
        print_tx_ = tx_frames_;
        print_rx_ = rx_frames_;
        return;
    }
    if (now_us - last_print_us_ < static_cast<int64_t>(kStatsPeriodMs) * 1000) {
        return;
    }
    PrintStats();
    last_print_us_ = now_us;
    print_tx_ = tx_frames_;
    print_rx_ = rx_frames_;
}

void SfdtAudio::PrintStats() {
    const uint32_t dtx = tx_frames_ - print_tx_;
    const uint32_t drx = rx_frames_ - print_rx_;
    const float rx_gap_avg_ms = rx_gap_n_ ? (float)rx_gap_sum_us_ / rx_gap_n_ / 1000.0f : 0.0f;
    const float tx_gap_avg_ms = tx_gap_n_ ? (float)tx_gap_sum_us_ / tx_gap_n_ / 1000.0f : 0.0f;

    ESP_LOGI(kTag,
             "downlink: dlRate=%s rx=%lu(+%lu) 320B=%lu 640B=%lu gap avg=%.1f max=%.1f ms | "
             "badlen=%lu unsup=%lu rate=%lu caps=%lu | "
             "uplink: %s ulRate=%s tx=%lu(+%lu) drop=%lu gap avg=%.1f max=%.1f ms",
             RateName(dl_rate_), (unsigned long)rx_frames_, (unsigned long)drx,
             (unsigned long)rx_320_, (unsigned long)rx_640_,
             rx_gap_avg_ms, (float)rx_gap_max_us_ / 1000.0f,
             (unsigned long)rx_bad_len_, (unsigned long)rx_unsupported_,
             (unsigned long)rate_frames_, (unsigned long)caps_frames_,
             uplink_enabled_ ? "on" : "off",
             RateName(ul_rate_), (unsigned long)tx_frames_, (unsigned long)dtx,
             (unsigned long)tx_drop_, tx_gap_avg_ms,
             (float)tx_gap_max_us_ / 1000.0f);
}
