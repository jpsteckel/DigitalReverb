import threading
import warnings
from math import gcd
from pathlib import Path

import numpy as np
import sounddevice as sd
import scipy.io.wavfile as wav
from scipy.signal import resample_poly

# --- Configuration ---
DEVICE_KEYWORD = "STM32 Reverb HIL"  # Matches iProduct string in your USB descriptor
SAMPLE_RATE = 48000
BLOCK_SIZE = 1024                    # Samples per callback (~21.3 ms)
TAIL_SECONDS = 5

wav_path = Path("Audio_tests\\Dry\\guitar_test_synth.wav")
output_path = Path("./returned_audio.wav")


def find_stm32_devices(keyword: str) -> tuple[int, int]:
    """Finds matching input and output PortAudio devices, even when they are separate."""
    devices = sd.query_devices()
    host_apis = sd.query_hostapis()
    matching = [
        (idx, dev)
        for idx, dev in enumerate(devices)
        if keyword.lower() in dev["name"].lower()
    ]

    device_pairs = []
    for _, dev in matching:
        host_api = dev["hostapi"]
        if any(pair[0] == host_api for pair in device_pairs):
            continue

        input_device = next(
            (idx for idx, dev in matching
             if dev["hostapi"] == host_api and dev["max_input_channels"] >= 1),
            None,
        )
        output_device = next(
            (idx for idx, dev in matching
             if dev["hostapi"] == host_api and dev["max_output_channels"] >= 1),
            None,
        )
        if input_device is not None and output_device is not None:
            latency = (
                devices[input_device]["default_high_input_latency"]
                + devices[output_device]["default_high_output_latency"]
            )
            device_pairs.append((host_api, latency, input_device, output_device))

    if not device_pairs:
        print("Available audio devices:\n", devices)
        raise RuntimeError(f"Could not find matching mono input and output devices for '{keyword}'")

    host_api, _, input_device, output_device = min(device_pairs, key=lambda pair: pair[1])
    print(f"Using {host_apis[host_api]['name']} for the STM32 audio pair")
    print(f"Found input device [{input_device}]: {devices[input_device]['name']}")
    print(f"Found output device [{output_device}]: {devices[output_device]['name']}")
    return input_device, output_device


def load_wav_for_playback(wav_path: Path) -> np.ndarray:
    with warnings.catch_warnings():
        warnings.filterwarnings(
            "ignore",
            message=r"Chunk \(non-data\) not understood, skipping it\.",
            category=wav.WavFileWarning,
        )
        file_sample_rate, data = wav.read(wav_path)
    if data.size == 0:
        raise ValueError(f"WAV file is empty: {wav_path}")

    if data.dtype == np.uint8:
        data = (data.astype(np.float32) - 128.0) / 128.0
    elif np.issubdtype(data.dtype, np.integer):
        scale = max(abs(np.iinfo(data.dtype).min), np.iinfo(data.dtype).max)
        data = data.astype(np.float32) / float(scale)
    else:
        data = data.astype(np.float32)

    if data.ndim == 2 and data.shape[1] > 0:
        data = data.mean(axis=1)
    elif data.ndim != 1:
        raise ValueError("Input WAV must contain mono or multichannel audio")

    if not np.all(np.isfinite(data)):
        raise ValueError(f"WAV file contains non-finite samples: {wav_path}")

    if file_sample_rate != SAMPLE_RATE:
        divisor = gcd(file_sample_rate, SAMPLE_RATE)
        data = resample_poly(
            data,
            SAMPLE_RATE // divisor,
            file_sample_rate // divisor,
            axis=0,
        ).astype(np.float32)

    return np.clip(data, -1.0, 1.0).astype(np.float32, copy=False)


def open_stm32_stream(input_dev_idx: int, output_dev_idx: int, callback) -> sd.Stream:
    """Opens a 48 kHz mono duplex stream, falling back to WASAPI exclusive if shared mode fails."""
    input_host_api = sd.query_hostapis()[sd.query_devices(input_dev_idx)["hostapi"]]["name"]
    if "WASAPI" in input_host_api.upper():
        extra_candidates = [
            ("shared", sd.WasapiSettings(exclusive=False)),
            ("exclusive", sd.WasapiSettings(exclusive=True)),
        ]
    else:
        extra_candidates = [("default", None)]

    last_error = None
    for mode, extra_settings in extra_candidates:
        try:
            stream = sd.Stream(
                device=(input_dev_idx, output_dev_idx),
                samplerate=SAMPLE_RATE,
                blocksize=BLOCK_SIZE,
                latency="high",
                dtype="float32",
                channels=(1, 1),
                extra_settings=extra_settings,
                callback=callback,
            )
            if mode == "exclusive":
                print("WASAPI shared mode failed; using WASAPI exclusive mode")
            return stream
        except sd.PortAudioError as exc:
            last_error = exc
    raise last_error


def main():
    playback = load_wav_for_playback(wav_path)
    tail_frames = SAMPLE_RATE * TAIL_SECONDS
    transmit = np.concatenate(
        (playback, np.zeros(tail_frames, dtype=np.float32)),
    )
    received = np.zeros_like(transmit)
    total_frames = len(transmit)
    input_dev_idx, output_dev_idx = find_stm32_devices(DEVICE_KEYWORD)

    callback_status_counts = [0, 0]
    capture_done = threading.Event()
    frame_cursor = 0

    def audio_callback(indata: np.ndarray, outdata: np.ndarray, frames: int, time_info, status):
        nonlocal frame_cursor
        if status.input_overflow:
            callback_status_counts[0] += 1
        if status.output_underflow:
            callback_status_counts[1] += 1

        outdata.fill(0.0)
        count = min(frames, total_frames - frame_cursor)
        if count:
            tx = transmit[frame_cursor:frame_cursor + count]
            rx = indata[:count, 0]
            outdata[:count, 0] = tx
            received[frame_cursor:frame_cursor + count] = rx
            frame_cursor += count

        if frame_cursor >= total_frames:
            capture_done.set()

    with open_stm32_stream(input_dev_idx, output_dev_idx, audio_callback):
        timeout = (total_frames / SAMPLE_RATE) + 30.0
        if not capture_done.wait(timeout=timeout):
            raise RuntimeError("Audio capture did not finish; check the selected UAC devices")

        wav.write(output_path, SAMPLE_RATE, received)

    print(f"Sent {len(playback) / SAMPLE_RATE:.2f} seconds from {wav_path}")
    print(f"Saved returned audio with a {TAIL_SECONDS}-second tail to {output_path}")
    if any(callback_status_counts):
        print(
            "Audio stream warnings: "
            f"{callback_status_counts[0]} input overflows, "
            f"{callback_status_counts[1]} output underflows"
        )


if __name__ == "__main__":
    main()