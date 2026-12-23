#!/usr/bin/env python3
"""Capture the ESP32-S3 downlink PCM dump (AUDIO_DOWNLINK_DUMP=1) and rebuild a WAV.

Firmware sends framed binary chunks on the USB-Serial-JTAG console, interleaved
with normal ESP_LOG text. Chunk layout (little endian):
  'SFDP' | type(1) | rate/marker(1) | seq(2) | len(2) | csum(2) | ts_ms(4) | payload
    type 1 = PCM, rate 1=8 kHz, 2=16 kHz
    type 2 = marker, rate/marker: 1=answered, 2=hangup, 3=downlink rate change

Usage:
  python tools/dump_downlink.py -p COM14 -d 30 -o dl_dump.wav
Stop early with Ctrl+C; what was captured is still parsed and saved.
"""
import argparse
import os
import struct
import sys
import time
import wave

try:
    import serial
except ImportError:
    print("missing pyserial: install with  pip install pyserial", file=sys.stderr)
    sys.exit(1)

MAGIC = b"SFDP"
HDR = 16


def capture(port, baud, duration, raw_path):
    p = serial.Serial(port, baud, timeout=0.1)
    try:
        p.reset_input_buffer()
    except Exception:
        pass

    buf = bytearray()
    end = time.time() + duration
    last_report = time.time()
    print("capturing %.0fs from %s -> %s" % (duration, port, raw_path), flush=True)
    try:
        while time.time() < end:
            try:
                d = p.read(65536)
            except Exception as e:
                print("(port read error: %s)" % e, flush=True)
                time.sleep(0.2)
                continue
            if d:
                buf += d
            now = time.time()
            if now - last_report >= 5.0:
                last_report = now
                print("  %.1fs: %d bytes" % (duration - (end - now), len(buf)), flush=True)
    except KeyboardInterrupt:
        print("Ctrl+C: stopping capture", flush=True)
    finally:
        try:
            p.close()
        except Exception:
            pass

    with open(raw_path, "wb") as f:
        f.write(buf)
    print("captured %d bytes" % len(buf), flush=True)
    return bytes(buf)


def parse(raw):
    chunks = []
    i = 0
    n = len(raw)
    skipped = bad_csum = bad_len = 0
    while True:
        j = raw.find(MAGIC, i)
        if j < 0:
            skipped += n - i
            break
        skipped += j - i
        i = j
        if i + HDR > n:
            break
        ftype, rate = raw[i + 4], raw[i + 5]
        seq = struct.unpack_from("<H", raw, i + 6)[0]
        ln = struct.unpack_from("<H", raw, i + 8)[0]
        csum = struct.unpack_from("<H", raw, i + 10)[0]
        ts = struct.unpack_from("<I", raw, i + 12)[0]
        if ln > 640 or ftype not in (1, 2) or i + HDR + ln > n:
            bad_len += 1
            i += 4
            continue
        payload = raw[i + HDR:i + HDR + ln]
        if (sum(payload) & 0xFFFF) != csum:
            bad_csum += 1
            i += 4
            continue
        chunks.append((ftype, rate, seq, ts, payload))
        i += HDR + ln
    return chunks, skipped, bad_csum, bad_len


def main():
    ap = argparse.ArgumentParser(description="Capture ESP32 downlink PCM dump and build WAV")
    ap.add_argument("-p", "--port", default="COM14",
                    help="ESP32 USB-Serial-JTAG port (default: COM14)")
    ap.add_argument("-b", "--baud", type=int, default=115200,
                    help="baud (USB-Serial-JTAG ignores it; default: 115200)")
    ap.add_argument("-d", "--duration", type=float, default=30.0,
                    help="capture seconds (default: 30)")
    ap.add_argument("-o", "--output", default="dl_dump.wav",
                    help="output WAV path (default: dl_dump.wav)")
    args = ap.parse_args()

    out_wav = os.path.abspath(args.output)
    base = os.path.splitext(out_wav)[0]
    raw_path = base + ".raw"
    txt_path = base + ".txt"

    chunks, skipped, bad_csum, bad_len = parse(
        capture(args.port, args.baud, args.duration, raw_path))

    pcm = [c for c in chunks if c[0] == 1]
    markers = [c for c in chunks if c[0] == 2]
    n8 = sum(1 for c in pcm if len(c[4]) == 320)
    n16 = sum(1 for c in pcm if len(c[4]) == 640)
    seq_gaps = sum(1 for a, b in zip(chunks, chunks[1:])
                   if ((b[2] - a[2]) & 0xFFFF) != 1)

    print()
    print("frames: pcm=%d markers=%d | skipped=%dB bad_csum=%d bad_len=%d | seq_gaps=%d"
          % (len(pcm), len(markers), skipped, bad_csum, bad_len, seq_gaps))
    print("frame lengths: 320B=%d 640B=%d" % (n8, n16))
    if not pcm:
        print("NO PCM captured. Check: firmware built with AUDIO_DOWNLINK_DUMP=1, "
              "correct COM port, and a call is active.")
        return 1

    # Rebuild 16 kHz mono WAV, honouring arrival timestamps: gaps become silence.
    out = bytearray()
    cursor_ms = pcm[0][3]
    inserted_ms = 0
    for ftype, rate, seq, ts, payload in chunks:
        if ftype != 1:
            continue
        gap = ts - cursor_ms
        if gap > 5:
            inserted_ms += gap
            out += b"\x00\x00" * (16000 * gap // 1000)
        if len(payload) == 320:
            # 8 kHz -> 16 kHz by duplicating each sample.
            doubled = bytearray(640)
            doubled[0::4] = payload[0::2]
            doubled[1::4] = payload[1::2]
            doubled[2::4] = payload[0::2]
            doubled[3::4] = payload[1::2]
            out += doubled
        else:
            out += payload
        cursor_ms = ts + 20

    with wave.open(out_wav, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(16000)
        w.writeframes(bytes(out))

    t0 = pcm[0][3]
    lines = []
    for ftype, rate, seq, ts, payload in markers:
        name = {1: "ANSWERED", 2: "HANGUP", 3: "DL-RATE"}.get(rate, "m%d" % rate)
        lines.append("%7.2f s  %s" % ((ts - t0) / 1000.0, name))

    secs = len(out) / 2.0 / 16000.0
    with open(txt_path, "w", encoding="utf-8") as f:
        f.write("wav: %s\n" % out_wav)
        f.write("audio: %.2f s (inserted %d ms silence) | pcm frames %d "
                "(320B=%d 640B=%d)\n" % (secs, inserted_ms, len(pcm), n8, n16))
        f.write("seq gaps: %d, skipped=%dB bad_csum=%d bad_len=%d\n"
                % (seq_gaps, skipped, bad_csum, bad_len))
        f.write("markers:\n")
        for line in lines:
            f.write("  %s\n" % line)

    print("wav: %s  %.2f s (inserted %d ms silence)" % (out_wav, secs, inserted_ms))
    for line in lines:
        print("  " + line)
    return 0


if __name__ == "__main__":
    sys.exit(main())
