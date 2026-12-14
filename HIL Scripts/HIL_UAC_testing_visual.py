import queue
import numpy as np
import sounddevice as sd
import scipy.io.wavfile as wav
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

# --- Configuration ---
DEVICE_KEYWORD = "STM32 Reverb HIL"  # Matches iProduct string in your USB descriptor
SAMPLE_RATE = 48000
BLOCK_SIZE = 1024                    # Samples per callback (~21.3 ms)
PLOT_WINDOW_MS = 100                 # Display 100 ms rolling window
WAV_FILE = None                      # Set to "dry_guitar.wav" to loop a guitar track, or None for test tone

PLOT_SAMPLES = int(SAMPLE_RATE * PLOT_WINDOW_MS / 1000)

rx_buffer = np.zeros(PLOT_SAMPLES, dtype=np.float32)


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


class SignalGenerator:
    """Provides either a looping mono WAV file or a continuous test tone."""
    def __init__(self, wav_path: str | None, fs: int):
        self.phase = 0
        self.wav_data = None
        if wav_path:
            file_fs, data = wav.read(wav_path)
            if file_fs != fs:
                raise ValueError(f"WAV sample rate ({file_fs} Hz) must match {fs} Hz")
            # Normalize integer WAV to float32 [-1.0, 1.0]
            if np.issubdtype(data.dtype, np.integer):
                data = data.astype(np.float32) / np.iinfo(data.dtype).max
            if data.ndim == 2 and data.shape[1] > 0:
                data = data.mean(axis=1)
            elif data.ndim != 1:
                raise ValueError("WAV file must contain mono or multichannel audio")
            self.wav_data = data

    def next_block(self, frames: int) -> np.ndarray:
        if self.wav_data is not None:
            idx = (self.phase + np.arange(frames)) % len(self.wav_data)
            self.phase = (self.phase + frames) % len(self.wav_data)
            return self.wav_data[idx]

        # A continuous test tone makes a missing return signal obvious in the rolling scope.
        t = (self.phase + np.arange(frames)) / SAMPLE_RATE
        self.phase += frames
        sig = 0.25 * np.sin(2.0 * np.pi * 440.0 * t)
        return sig.astype(np.float32)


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
    input_dev_idx, output_dev_idx = find_stm32_devices(DEVICE_KEYWORD)
    source = SignalGenerator(WAV_FILE, SAMPLE_RATE)

    # Lock-free queue passing (tx_block, rx_block) from real-time audio thread to GUI thread
    plot_queue: queue.Queue[tuple[np.ndarray, np.ndarray]] = queue.Queue(maxsize=32)
    callback_status_counts = [0, 0]

    def audio_callback(indata: np.ndarray, outdata: np.ndarray, frames: int, time_info, status):
        if status.input_overflow:
            callback_status_counts[0] += 1
        if status.output_underflow:
            callback_status_counts[1] += 1

        # 1. Generate dry samples to send to STM32 (USB OUT)
        tx = source.next_block(frames)
        outdata[:, 0] = tx

        # 2. Capture wet samples returned from STM32 (USB IN)
        rx = indata[:, 0].copy()
        n = min(frames, len(rx_buffer))
        rx_buffer[:-n] = rx_buffer[n:]
        rx_buffer[-n:] = rx[-n:]
        
        # 3. Push to plot queue without blocking the real-time audio thread
        try:
            plot_queue.put_nowait((tx, rx))
        except queue.Full:
            pass
        
    def out_audio_callback(outdata: np.ndarray, frames: int, time_info, status):
        if status.output_underflow:
            callback_status_counts[1] += 1

        outdata[:, 0] = rx_buffer[-frames:]

    # Rolling display buffers
    tx_ring = np.zeros(PLOT_SAMPLES, dtype=np.float32)
    rx_ring = np.zeros(PLOT_SAMPLES, dtype=np.float32)
    time_axis_ms = np.linspace(-PLOT_WINDOW_MS, 0, PLOT_SAMPLES)

    # Plot dry mono audio sent to the STM32 and wet mono audio returned from it.
    plt.style.use("dark_background")
    fig, axes = plt.subplots(2, 1, figsize=(12, 6), sharex=True, sharey=True)
    fig.suptitle(f"STM32 UAC 1.0 HIL Scope ({SAMPLE_RATE} Hz, 24-bit Mono)", fontsize=13)

    titles = ["TX Mono (Dry -> STM32)", "RX Mono (Wet <- STM32)"]
    colors = ["#38bdf8", "#4ade80"]
    lines = []

    for row, ax in enumerate(axes):
        ax.set_title(titles[row], fontsize=10)
        ax.set_ylim(-1.05, 1.05)
        ax.grid(True, alpha=0.25)
        if row == 1:
            ax.set_xlabel("Time (ms)")
        ax.set_ylabel("Amplitude")
        (line,) = ax.plot(time_axis_ms, np.zeros(PLOT_SAMPLES), color=colors[row], lw=1.0)
        lines.append(line)

    def update_plot(_frame):
        nonlocal tx_ring, rx_ring
        while True:
            try:
                tx_blk, rx_blk = plot_queue.get_nowait()
            except queue.Empty:
                break

            n = len(tx_blk)
            if n > PLOT_SAMPLES:
                tx_blk = tx_blk[-PLOT_SAMPLES:]
                rx_blk = rx_blk[-PLOT_SAMPLES:]
                n = PLOT_SAMPLES

            if n == 0:
                continue

            tx_ring = np.roll(tx_ring, -n)
            rx_ring = np.roll(rx_ring, -n)
            tx_ring[-n:] = tx_blk
            rx_ring[-n:] = rx_blk

        lines[0].set_ydata(tx_ring)
        lines[1].set_ydata(rx_ring)
        if any(callback_status_counts):
            fig.suptitle(
                f"STM32 UAC 1.0 HIL Scope ({SAMPLE_RATE} Hz, 24-bit Mono) - "
                f"input overflows: {callback_status_counts[0]}, "
                f"output underflows: {callback_status_counts[1]}"
            )
        return lines

    # Open 24-bit full-duplex stream (PortAudio packs float32 [-1, 1] into 24-bit PCM automatically)
    with open_stm32_stream(input_dev_idx, output_dev_idx, audio_callback):
        # Keep the speaker stream running alongside the STM32 stream. The output
        # stream is automatically started by its context manager.
        with sd.OutputStream(
            device=sd.default.device[1],
            samplerate=SAMPLE_RATE,
            blocksize=BLOCK_SIZE,
            latency="high",
            dtype="float32",
            channels=1,
            callback=out_audio_callback,
        ):
            ani = FuncAnimation(fig, update_plot, interval=50, blit=True, cache_frame_data=False)
            plt.tight_layout()
            plt.show()

    print("Audio streams closed.")


if __name__ == "__main__":
    main()