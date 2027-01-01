"""Direct mode core (isolated; no UI, no bridge/cloud code touched).

Chain: INMP441 -> ESP32-S3 --WiFi UDP 8768 (48k mono)--> this module
       -> local RVC via existing RVCClient/LocalServer protocol
          (wire in 16k, out 32k, unchanged)
       -> WiFi UDP 8766 (48k mono, bridge packet format) --> ESP32
       -> USB UAC microphone -> phone.

Packet format (both directions, same as bridge):
    4-byte little-endian sequence + 480 int16 mono samples @48k
    = 964 bytes = 10 ms.

Discovery / rendezvous:
    ESP32 broadcasts ``RVCDIRECT <esp32_ip>`` on UDP 8767 every 2 s
    (distinct prefix from bridge's ``RVCBRIDGE`` so the two modes
    never cross-connect).  On learning the ESP32 address (discovery
    or manual IP) the PC sends a hello packet ``RVCH`` to ESP32:8766;
    the firmware records the PC IP from it (upstream target is that
    IP:8768) without pushing audio.  Downstream audio packets also
    refresh the learned PC IP on the firmware side.

This module is transport + resampling only.  Starting LocalServer,
connecting RVCClient, model/parameter/articulation config and all UI
stay with the caller, exactly as in the existing local mode.

Sizzle/click hygiene (2027-01-01, after first live test):
upstream 0.5 gain + smoothed noise gate + FIR lowpass before the
48k->16k decimation (a 3-tap average aliases INMP441 hiss above
8 kHz back into band); downstream soft limiter + short crossfade
from the previous chunk's last sample at every chunk edge.
Sustained-passthrough detection: ``on_passthrough(reason)`` fires
once after ``passthrough_frame_threshold`` consecutive AUDIO_OUT
frames that look like passthrough (engine mode != "rvc", or
inference_ms < 2); a healthy frame re-arms it.  UI wires the
callback; the core only reports.
"""
from __future__ import annotations

import math
import socket
import struct
import threading
import time
from array import array
from typing import Callable, Optional

UPSTREAM_PORT = 8768      # ESP32 -> PC, raw mic audio 48k
DOWNSTREAM_PORT = 8766    # PC -> ESP32, converted audio 48k (bridge fmt)
DISCOVERY_PORT = 8767     # ESP32 broadcast "RVCDIRECT <ip>"
DISCOVERY_PREFIX = "RVCDIRECT"
HELLO = b"RVCH"           # PC -> ESP32:8766, teaches firmware the PC IP

ESP_RATE = 48000
WIRE_IN_RATE = 16000      # matches client.config WIRE_INPUT_SAMPLE_RATE
WIRE_OUT_RATE = 32000     # matches client.config WIRE_OUTPUT_SAMPLE_RATE
SAMPLES_PER_PKT = 480     # 10 ms @ 48k
PKT_BYTES = 4 + SAMPLES_PER_PKT * 2
TX_QUEUE_CAP = 30          # packets = 300 ms downstream latency cap
TX_FAST_THRESHOLD = 15     # above this, pace at 9 ms to drain


# ---------------------------------------------------------------- packets
def encode_packet(seq: int, pcm48: bytes) -> bytes:
    """One downstream/upstream packet; pcm48 must be 480 int16 samples."""
    if len(pcm48) != SAMPLES_PER_PKT * 2:
        raise ValueError(f"packet PCM must be {SAMPLES_PER_PKT * 2} bytes, "
                         f"got {len(pcm48)}")
    return struct.pack("<I", int(seq) & 0xFFFFFFFF) + bytes(pcm48)


def decode_packet(data: bytes):
    """Return (seq, pcm_bytes) or None for a malformed packet."""
    if len(data) != PKT_BYTES:
        return None
    return struct.unpack_from("<I", data)[0], bytes(data[4:])


def parse_discovery(data: bytes) -> Optional[str]:
    """'RVCDIRECT 192.168.1.10' -> '192.168.1.10'; anything else None.

    Bridge broadcasts ('RVCBRIDGE ...') are deliberately ignored so
    direct mode can never latch onto a bridge-mode board.
    """
    try:
        parts = data.decode("ascii", "strict").strip().split()
    except (UnicodeDecodeError, AttributeError):
        return None
    if len(parts) != 2 or parts[0] != DISCOVERY_PREFIX:
        return None
    try:
        socket.inet_aton(parts[1])
    except OSError:
        return None
    return parts[1]


# -------------------------------------------------------------- resampling
def _samples(pcm: bytes) -> array:
    a = array("h")
    a.frombytes(pcm[:len(pcm) - len(pcm) % 2])
    if struct.pack("=h", 1) != struct.pack("<h", 1):  # big-endian host
        a.byteswap()
    return a


def _pcm(samples) -> bytes:
    a = array("h", (max(-32768, min(32767, int(round(s))))
                    for s in samples))
    if struct.pack("=h", 1) != struct.pack("<h", 1):
        a.byteswap()
    return a.tobytes()


def _fir_lowpass_coeffs(taps: int = 63, cutoff_hz: float = 7400.0,
                        rate: int = ESP_RATE) -> list:
    """Hamming-windowed sinc lowpass, DC gain normalised to 1."""
    mid = (taps - 1) / 2.0
    fc = cutoff_hz / rate            # cycles per sample
    coeffs = []
    for i in range(taps):
        x = i - mid
        sinc = (2 * fc if x == 0 else
                math.sin(2 * math.pi * fc * x) / (math.pi * x))
        window = 0.54 - 0.46 * math.cos(2 * math.pi * i / (taps - 1))
        coeffs.append(sinc * window)
    total = sum(coeffs)
    return [c / total for c in coeffs]


# Anti-alias filter for 48k->16k: everything above the 8 kHz output
# Nyquist (INMP441 hiss lives there) must be gone before decimating,
# or it folds back into band as sizzle.  63 taps @48k = 1.3 ms span,
# ~0.65 ms group delay.  A 3-tap average (the old code) barely
# attenuates 8-16 kHz.  Cutoff 7.4 kHz (raised from 7.0, 2027-01-01
# muffled-speech round): measured response 6.5 kHz -0.4 dB /
# 7 kHz -2.4 dB (was -1.8 / -6.0, audibly dulling presence), while
# 9 kHz (folds to 7 kHz) is still -54 dB and 12 kHz -58 dB.
_FIR_COEFFS = _fir_lowpass_coeffs()


class FirDecimator48To16:
    """Stateful 48k->16k decimator: FIR lowpass, then take every 3rd.

    State carries across packets, so packet edges do not click.
    Feed lengths need not be multiples of 3; phase is tracked.
    """

    def __init__(self, coeffs=None):
        self._coeffs = list(coeffs or _FIR_COEFFS)
        self.reset()

    def reset(self):
        self._hist = [0.0] * (len(self._coeffs) - 1)
        self._phase = 0              # samples seen mod 3

    def process(self, pcm48: bytes) -> bytes:
        s = _samples(pcm48)
        if not s:
            return b""
        coeffs = self._coeffs
        buf = self._hist + [float(v) for v in s]
        out = []
        # Output for input index i (global phase 0) is the FIR dot
        # product ending at buf position i + len(hist).
        start = len(self._hist)
        for i in range(len(s)):
            if (self._phase + i) % 3 == 0:
                end = start + i + 1
                window = buf[end - len(coeffs):end]
                out.append(sum(c * v for c, v in zip(coeffs, window)))
        self._phase = (self._phase + len(s)) % 3
        self._hist = buf[-(len(coeffs) - 1):]
        return _pcm(out)


def resample_48k_to_16k(pcm: bytes) -> bytes:
    """Decimate 3:1 behind the FIR anti-alias lowpass (stateless).

    Zero history: the first ~1 ms ramps in.  The core uses a
    stateful :class:`FirDecimator48To16` instead; this wrapper
    keeps the old call shape for one-shot conversions.
    """
    return FirDecimator48To16().process(pcm)


def resample_32k_to_48k(pcm: bytes) -> bytes:
    """Linear-interpolate 2:3.  N input samples -> floor(3N/2) out."""
    s = _samples(pcm)
    if not s:
        return b""
    out = []
    n_out = len(s) * 3 // 2
    for i in range(n_out):
        pos = i * 2 / 3
        j = int(pos)
        frac = pos - j
        nxt = s[j + 1] if j + 1 < len(s) else s[j]
        out.append(s[j] * (1.0 - frac) + nxt * frac)
    return _pcm(out)


def resample_int16(pcm: bytes, src_rate: int, dst_rate: int) -> bytes:
    """Linear resample any rate pair (stateless, phase starts at 0).

    The downstream path must honour the AUDIO_OUT meta sample_rate:
    1227 tgt_sr may be 40k/48k, and assuming 32k stretches audio
    1.25-1.5x (queue growth, pitch drop, metallic noise).  The core
    uses StatefulResampler so chunk edges keep phase continuity.
    """
    src_rate, dst_rate = int(src_rate), int(dst_rate)
    if src_rate <= 0 or dst_rate <= 0:
        raise ValueError(f"bad resample rates {src_rate} -> {dst_rate}")
    if src_rate == dst_rate:
        return bytes(pcm[:len(pcm) - len(pcm) % 2])
    if (src_rate, dst_rate) == (ESP_RATE, WIRE_IN_RATE):
        return resample_48k_to_16k(pcm)
    samples = _samples(pcm)
    if not samples:
        return b""
    n_out = int(round(len(samples) * dst_rate / src_rate))
    out = []
    for i in range(n_out):
        pos = i * src_rate / dst_rate
        j = int(pos)
        frac = pos - j
        nxt = samples[j + 1] if j + 1 < len(samples) else samples[j]
        out.append(samples[j] * (1.0 - frac) + nxt * frac)
    return _pcm(out)


class StatefulResampler:
    """Linear resampler carrying fractional phase + last sample.

    Per-chunk stateless resampling restarts phase at every RVC
    block (every 50-100 ms), which clicks/combs at joins.  This
    keeps a continuous output timeline: output sample k maps to
    input position k*src/dst across chunk boundaries.
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self._src_rate = None
        self._pos = 0.0        # next output pos in input samples,
                               # relative to current chunk start
        self._prev_last = None

    def process(self, pcm: bytes, src_rate: int, dst_rate: int) -> bytes:
        src_rate, dst_rate = int(src_rate), int(dst_rate)
        if src_rate != self._src_rate:
            self.reset()
            self._src_rate = src_rate
        samples = _samples(pcm)
        if not samples:
            return b""
        if src_rate == dst_rate:
            self._prev_last = float(samples[-1])
            return bytes(pcm[:len(pcm) - len(pcm) % 2])
        step = src_rate / dst_rate
        out = []
        pos = self._pos
        # Emit while the interpolation point lies in this chunk;
        # the final sample pairs with the next chunk's first.
        while pos < len(samples) - 1e-9:
            j = int(math.floor(pos))
            frac = pos - j
            if j < 0:  # before chunk: blend prev chunk tail in
                a = self._prev_last if self._prev_last is not None else samples[0]
                out.append(a * (1.0 - frac) + samples[0] * frac)
            else:
                nxt = samples[j + 1] if j + 1 < len(samples) else samples[j]
                out.append(samples[j] * (1.0 - frac) + nxt * frac)
            pos += step
        self._pos = pos - len(samples)
        self._prev_last = float(samples[-1])
        return _pcm(out)


# ------------------------------------------------------- upstream cleanup
def mic_sensitivity_settings(value) -> dict:
    """Map the 0-100 麦克风灵敏度 slider to gate/AGC/gain settings.

    Widened 2027-01-01 (Td: 0 vs 50 barely differed).  0 = least
    sensitive (close/loud only): gate opens at -32 dBFS, AGC max
    1x (no lift), upstream gain 0.3.  100 = most sensitive
    (distant/quiet): opens at -60 dBFS, AGC max 4x, gain 0.8.
    Default 50: -46 dBFS / target -21 dBFS / 2.5x / gain 0.55,
    near the previous fixed behaviour.  Close = open - 6 dB.
    """
    try:
        v = min(100.0, max(0.0, float(value)))
    except (TypeError, ValueError):
        v = 50.0
    t = v / 100.0
    open_db = -32.0 - 28.0 * t
    return {
        "sensitivity": int(round(v)),
        "open_db": open_db,
        "close_db": open_db - 6.0,
        "agc_target_db": -26.0 + 10.0 * t,
        "agc_max_gain": 1.0 + 3.0 * t,
        "gain": 0.3 + 0.5 * t,
    }


class Biquad:
    """RBJ biquad (direct form I), stateful across packets."""

    def __init__(self, b, a):
        self.b = b; self.a = a
        self.x1 = self.x2 = self.y1 = self.y2 = 0.0

    @classmethod
    def _make(cls, kind, freq, rate, q=0.7071, gain_db=0.0):
        w = 2 * math.pi * freq / rate
        alpha = math.sin(w) / (2 * q)
        cw = math.cos(w)
        if kind == "highpass":
            b = [(1 + cw) / 2, -(1 + cw), (1 + cw) / 2]
            a = [1 + alpha, -2 * cw, 1 - alpha]
        elif kind == "lowshelf":
            A = 10 ** (gain_db / 40.0)
            sq = 2 * math.sqrt(A) * alpha
            b = [A * ((A + 1) - (A - 1) * cw + sq),
                 2 * A * ((A - 1) - (A + 1) * cw),
                 A * ((A + 1) - (A - 1) * cw - sq)]
            a = [(A + 1) + (A - 1) * cw + sq,
                 -2 * ((A - 1) + (A + 1) * cw),
                 (A + 1) + (A - 1) * cw - sq]
        elif kind == "peaking":
            A = 10 ** (gain_db / 40.0)
            b = [1 + alpha * A, -2 * cw, 1 - alpha * A]
            a = [1 + alpha / A, -2 * cw, 1 - alpha / A]
        else:
            raise ValueError(kind)
        return cls([v / a[0] for v in b], [v / a[0] for v in a])

    @classmethod
    def highpass(cls, freq, rate, q=0.7071):
        return cls._make("highpass", freq, rate, q)

    @classmethod
    def lowshelf(cls, freq, rate, gain_db, q=0.7071):
        return cls._make("lowshelf", freq, rate, q, gain_db)

    @classmethod
    def peaking(cls, freq, rate, gain_db, q=1.0):
        return cls._make("peaking", freq, rate, q, gain_db)

    def process_sample(self, x):
        y = (self.b[0] * x + self.b[1] * self.x1 + self.b[2] * self.x2
             - self.a[1] * self.y1 - self.a[2] * self.y2)
        self.x2, self.x1 = self.x1, x
        self.y2, self.y1 = self.y1, y
        return y

    def response_db(self, freq, rate):
        """Magnitude response (dB) at freq, for tests/diagnostics."""
        w = 2 * math.pi * freq / rate
        def poly(c):
            return (c[0] + c[1] * complex(math.cos(w), -math.sin(w))
                    + c[2] * complex(math.cos(2 * w), -math.sin(2 * w)))
        return 20 * math.log10(abs(poly(self.b)) / abs(poly(self.a)))


def upstream_eq_filters(rate=ESP_RATE):
    """Fresh EQ chain: rumble cut + boom shelf + presence lift.

    Recording spectrum (2027-01-01): 79.6% of energy 100-300 Hz,
    ~5% above 1 kHz = boomy/muffled.  2nd-order HP 120 Hz cuts
    rumble/handling, low shelf 250 Hz -6 dB tames boom, peaking
    4 kHz +3 dB restores presence.  Measured combined: 60 Hz
    about -16 dB, 150 Hz about -7 dB, 1 kHz ~0 dB, 4 kHz +3 dB.
    """
    return [Biquad.highpass(120.0, rate),
            Biquad.lowshelf(250.0, rate, -6.0),
            Biquad.peaking(4000.0, rate, 3.0, q=1.0)]


class UpstreamProcessor:
    """INMP441 cleanup at 48k: DC removal + noise gate.

    Raw INMP441 output carries a DC offset and constant hiss; fed
    straight to RVC/phone that reads as loud background noise even
    in silence.  EQ chain (HP 120 Hz, low shelf -6 dB, presence +3 dB)
    removes DC/rumble/boom, then
    a gate with hysteresis, hold and per-sample exponential gain
    smoothing silences below-threshold hiss without chopping speech
    onsets or clicking at gate edges.  A fixed 0.5 output gain
    leaves headroom: the raw mic runs hot and clipped peaks into
    RVC read as sizzle.  Thresholds are RMS dBFS over each 10 ms
    packet (measured after EQ, before output gain, so rumble
    alone cannot open the gate).
    """
    HOLD_PACKETS = 30          # 300 ms hold after speech
    ATTACK = 0.01              # exp. smoothing coef (~2 ms tau)
    RELEASE = 0.0003           # exp. smoothing coef (~35 ms tau)
    GAIN = 0.55                # default; slider-driven (0.3-0.8)
    EXPANDER_RATIO = 3.0       # below close: extra attenuation slope
    EXPANDER_FLOOR = 0.03      # never hard-mute (room tone remains)
    AGC_COEF = 0.008           # per 10 ms packet (~1.25 s tau)

    def __init__(self, open_db=None, close_db=None, sensitivity=50):
        self._sensitivity = 50
        self.OPEN_DB = -48.0
        self.CLOSE_DB = -54.0
        self.agc_target_db = -21.0
        self.agc_max_gain = 2.5
        self.gain = 0.55
        self.set_sensitivity(sensitivity)
        if open_db is not None:    # explicit overrides (tests)
            self.OPEN_DB = float(open_db)
        if close_db is not None:
            self.CLOSE_DB = float(close_db)
        self._eq = upstream_eq_filters()
        self._gain = 0.0
        self._open = False
        self._hold = 0
        self.last_rms_db = -120.0
        self._agc = 1.0            # slow AGC multiplier

    @property
    def sensitivity(self) -> int:
        return self._sensitivity

    def set_sensitivity(self, value) -> dict:
        """Live-apply the slider; DSP state/gain are preserved."""
        settings = mic_sensitivity_settings(value)
        self._sensitivity = settings["sensitivity"]
        self.OPEN_DB = settings["open_db"]
        self.CLOSE_DB = settings["close_db"]
        self.agc_target_db = settings["agc_target_db"]
        self.agc_max_gain = settings["agc_max_gain"]
        self.gain = settings["gain"]
        return settings

    def reset(self):
        sensitivity = self._sensitivity
        open_db, close_db = self.OPEN_DB, self.CLOSE_DB
        self.__init__(open_db=open_db, close_db=close_db,
                      sensitivity=sensitivity)

    def process(self, pcm48: bytes) -> bytes:
        s = _samples(pcm48)
        if not s:
            return b""
        hp = []
        eq = self._eq
        for x in s:
            y = float(x)
            for f in eq:
                y = f.process_sample(y)
            hp.append(y)
        rms = math.sqrt(sum(v * v for v in hp) / len(hp))
        self.last_rms_db = (20 * math.log10(rms / 32768.0)
                            if rms > 0 else -120.0)
        if self.last_rms_db >= self.OPEN_DB:
            self._open = True
            self._hold = self.HOLD_PACKETS
        elif self._open:
            if self._hold > 0:
                self._hold -= 1
            elif self.last_rms_db < self.CLOSE_DB:
                self._open = False
        # Slow AGC: distant speech is quiet on INMP441; lift it
        # toward the sensitivity target only on packets at/above
        # the open threshold (not during hold tail, which pumped
        # room noise up between words).  Cap 3x, ~1.25 s tau.
        if rms > 0 and self.last_rms_db >= self.OPEN_DB:
            target_rms = 32768.0 * 10 ** (self.agc_target_db / 20.0)
            want = min(self.agc_max_gain,
                       max(0.3, target_rms / rms))
            self._agc += (want - self._agc) * self.AGC_COEF
        if self._open:
            target = 1.0
        else:
            # Expander, not hard mute: below the close threshold,
            # attenuate progressively (ratio slope) down to a small
            # floor.  Speech tails/quiet syllables fade instead of
            # chopping, and gate edges stop pumping audibly.
            below = self.last_rms_db - self.CLOSE_DB   # <= 0 here
            target = max(
                self.EXPANDER_FLOOR,
                10 ** (below * (self.EXPANDER_RATIO - 1.0) / 20.0))
        gain = self._gain
        out = []
        for v in hp:
            # Exponential smoothing: no slope discontinuity at the
            # ends of the ramp (a linear ramp clicks there).
            coef = self.ATTACK if target > gain else self.RELEASE
            gain += (target - gain) * coef
            out.append(v * gain * self.gain * self._agc)
        self._gain = gain
        return _pcm(out)



def _fft(values, invert=False):
    """Iterative radix-2 FFT (len must be a power of two)."""
    n = len(values)
    j = 0
    a = list(values)
    for i in range(1, n):
        bit = n >> 1
        while j & bit:
            j ^= bit
            bit >>= 1
        j |= bit
        if i < j:
            a[i], a[j] = a[j], a[i]
    length = 2
    while length <= n:
        ang = 2 * math.pi / length * (1 if invert else -1)
        wlen = complex(math.cos(ang), math.sin(ang))
        for i in range(0, n, length):
            w = 1.0 + 0j
            half = length // 2
            for k in range(half):
                u = a[i + k]
                v = a[i + k + half] * w
                a[i + k] = u + v
                a[i + k + half] = u - v
                w *= wlen
        length <<= 1
    if invert:
        a = [v / n for v in a]
    return a


class SpectralSuppressor16k:
    """Spectral-subtraction denoiser at 16 kHz, FFT 256/hop 128.

    16 ms window, ~16 ms algorithmic delay (one window buffered).
    Noise PSD by minimum statistics: bins fall fast toward quieter
    frames, rise very slowly, so pauses teach the noise floor and
    speech does not teach itself away.  Gain per bin =
    max(FLOOR, 1 - ALPHA*noise/psd), smoothed across frames to
    limit musical noise.  Hann OLA with window-sum normalisation.
    Input/output lengths match over time; output lags input by
    one window (first window emits silence).
    """
    FFT = 256
    HOP = 128
    ALPHA = 3.0
    FLOOR = 0.08                # -20 dB max suppression per bin

    def __init__(self):
        self.reset()

    def reset(self):
        self._in = []
        self._ola = [0.0] * self.FFT
        self._wsum = [0.0] * self.FFT
        self._noise = None
        self._gains = [1.0] * (self.FFT // 2 + 1)
        self._window = [0.5 - 0.5 * math.cos(
            2 * math.pi * i / self.FFT) for i in range(self.FFT)]

    def _frame(self, frame):
        win = self._window
        spec = _fft([complex(frame[i] * win[i], 0.0)
                     for i in range(self.FFT)])
        half = self.FFT // 2
        psd = [spec[k].real ** 2 + spec[k].imag ** 2
               for k in range(half + 1)]
        if self._noise is None:
            self._noise = [p * 0.3 for p in psd]
        gains = []
        for k in range(half + 1):
            noise = self._noise[k]
            if psd[k] < noise:
                noise = 0.7 * noise + 0.3 * psd[k]
            else:
                noise *= 1.003
            self._noise[k] = noise
            g = 1.0 - self.ALPHA * noise / max(psd[k], 1e-9)
            g = max(self.FLOOR, min(1.0, g))
            g = 0.5 * self._gains[k] + 0.5 * g
            self._gains[k] = g
            gains.append(g)
        for k in range(self.FFT):
            spec[k] *= gains[k if k <= half else self.FFT - k]
        time = _fft(spec, invert=True)
        for i in range(self.FFT):
            self._ola[i] += time[i].real * win[i]
            self._wsum[i] += win[i] * win[i]
        out = []
        for i in range(self.HOP):
            w = self._wsum[i]
            out.append(self._ola[i] / w if w > 1e-6 else 0.0)
        self._ola = self._ola[self.HOP:] + [0.0] * self.HOP
        self._wsum = self._wsum[self.HOP:] + [0.0] * self.HOP
        return out

    def process(self, pcm16: bytes) -> bytes:
        s = _samples(pcm16)
        if not s:
            return b""
        self._in.extend(float(v) for v in s)
        out = []
        while len(self._in) >= self.FFT:
            out.extend(self._frame(self._in[:self.FFT]))
            del self._in[:self.HOP]
        return _pcm(out)


class DownstreamProcessor:
    """RVC output cleanup at 48k: soft limiter + chunk-edge crossfade.

    Soft limiter: linear below ``THRESHOLD`` of full scale, tanh
    knee above it, asymptote at full scale.  Server-side hard
    clipping plus 32k->48k interpolation overshoot otherwise reach
    the phone as harsh sizzle on loud peaks.

    Edge crossfade: the first ``CROSSFADE_SAMPLES`` of each chunk
    blend from the previous chunk's last emitted sample to the
    chunk's own samples.  RVC blocks are not guaranteed sample-
    continuous at their joins; an unblended step clicks.  When the
    join already is continuous the blend is a no-op.  No samples
    are held back, so no latency is added and lengths are exact.
    """
    THRESHOLD = 0.55           # of full scale; linear below this
    CEILING = 0.85             # asymptote; peaks never near clip
    CROSSFADE_SAMPLES = 96     # 2 ms at 48 kHz

    def __init__(self):
        self.reset()

    # One-pole smoothing; alpha 0.96 is very gentle (measured
    # -0.15 dB @7 kHz, -0.45 dB @14 kHz).  The previous 0.85
    # (-0.65/-1.8 dB) dulled presence on top of the upstream FIR;
    # clarity round 2027-01-01 keeps only click smoothing.
    LP_ALPHA = 0.96

    def reset(self):
        self._prev_last = 0.0    # stream starts from silence
        self._lp = 0.0

    def process(self, pcm48: bytes) -> bytes:
        s = _samples(pcm48)
        if not s:
            return b""
        t = self.THRESHOLD * 32768.0
        headroom = self.CEILING * 32768.0 - t
        out = []
        lp = self._lp
        for v in s:
            lp += self.LP_ALPHA * (v - lp)
            v = lp
            a = abs(v)
            if a <= t:
                out.append(float(v))
            else:
                limited = t + headroom * math.tanh((a - t) / headroom)
                out.append(limited if v >= 0 else -limited)
        n = min(self.CROSSFADE_SAMPLES, len(out))
        prev = self._prev_last
        for i in range(n):
            w = (i + 1) / (n + 1)   # 0<w<1, reaches 1 after the fade
            out[i] = prev * (1.0 - w) + out[i] * w
        self._lp = lp
        self._prev_last = out[-1]
        return _pcm(out)


class Packetizer:
    """Accumulate 48k PCM, emit whole 480-sample packets, keep rest."""

    def __init__(self):
        self._buf = bytearray()

    def feed(self, pcm48: bytes) -> list:
        self._buf += pcm48[:len(pcm48) - len(pcm48) % 2]
        size = SAMPLES_PER_PKT * 2
        packets = []
        while len(self._buf) >= size:
            packets.append(bytes(self._buf[:size]))
            del self._buf[:size]
        return packets

    @property
    def buffered_bytes(self) -> int:
        return len(self._buf)

    def clear(self):
        self._buf.clear()


# ------------------------------------------------------------------- core
class DirectModeCore:
    """UDP <-> RVCClient bridge for direct mode.  No UI.

    ``rvc_client`` is an already-connected RVCClient (or a fake with
    ``send_audio(pcm, seq, sample_rate)``).  The caller wires
    ``rvc_client.on_audio = core.on_audio`` and owns LocalServer,
    model selection and parameter config.
    """

    def __init__(self, rvc_client, esp32_ip: str = "",
                 sample_length: float = 0.26,
                 upstream_port: int = UPSTREAM_PORT,
                 downstream_port: int = DOWNSTREAM_PORT,
                 discovery_port: int = DISCOVERY_PORT,
                 enable_discovery: bool = True,
                 on_status: Optional[Callable[[dict], None]] = None,
                 on_passthrough: Optional[Callable[[str], None]] = None,
                 passthrough_frame_threshold: int = 20,
                 mic_sensitivity: float = 50,
                 socket_factory=socket.socket):
        self.rvc = rvc_client
        self.esp32_ip = esp32_ip or ""
        self.sample_length = float(sample_length)
        self.upstream_port = int(upstream_port)
        self.downstream_port = int(downstream_port)
        self.discovery_port = int(discovery_port)
        self.enable_discovery = enable_discovery
        self.on_status = on_status
        # Fired once per sustained-passthrough episode with a human
        # reason; may also be assigned after construction (UI wires
        # it when the direct card is built).
        self.on_passthrough = on_passthrough
        self.passthrough_frame_threshold = max(
            1, int(passthrough_frame_threshold))
        self._passthrough_streak = 0
        self._passthrough_notified = False
        self._socket_factory = socket_factory

        self._stop = threading.Event()
        self._threads: list = []
        self._rx_sock = None
        self._tx_sock = None
        self._disc_sock = None

        self._in16 = bytearray()          # accumulated 16k PCM for RVC
        self._in_lock = threading.Lock()
        self._rvc_seq = 0
        self._last_up_seq: Optional[int] = None

        self._processor = UpstreamProcessor(
            sensitivity=mic_sensitivity)
        self._decimator = FirDecimator48To16()
        self._suppressor = SpectralSuppressor16k()
        self._downstream = DownstreamProcessor()
        self._out_resampler = StatefulResampler()
        self.upstream_tap = None  # callable(pcm48 processed) for dry-voice record
        self._packetizer = Packetizer()
        self._tx_queue: list = []         # 480-sample PCM chunks
        self._tx_cond = threading.Condition()
        self._down_seq = 0

        self.stats = {
            "running": False, "esp32_ip": self.esp32_ip,
            "upstream_rx": 0, "upstream_lost": 0, "upstream_dup": 0,
            "rvc_blocks_sent": 0, "downstream_tx": 0,
            "downstream_queued": 0, "downstream_queued_ms": 0,
            "downstream_dropped": 0, "output_sample_rate": None,
            "hello_sent": 0,
            "last_upstream_at": None, "last_downstream_at": None,
            "inference_ms": None, "engine_mode": "", "engine_reason": "",
            "model": "", "upstream_rms_db": None,
            "mic_sensitivity": self._processor.sensitivity,
            "passthrough_streak": 0, "passthrough_suspected": False,
            "passthrough_reason": "",
            "error": "",
        }

    # -- lifecycle ---------------------------------------------------
    @property
    def running(self) -> bool:
        return not self._stop.is_set() and bool(self._threads)

    @property
    def block_samples_16k(self) -> int:
        return max(160, int(WIRE_IN_RATE * self.sample_length))

    def start(self):
        if self.running:
            return self.stats
        self._stop.clear()
        # Fresh session: DSP state and passthrough detection re-arm.
        self._processor.reset()
        self._decimator.reset()
        self._suppressor.reset()
        self._downstream.reset()
        self._out_resampler.reset()
        self._passthrough_streak = 0
        self._passthrough_notified = False
        self.stats["passthrough_streak"] = 0
        self.stats["passthrough_suspected"] = False
        self.stats["passthrough_reason"] = ""
        self._rx_sock = self._socket_factory(socket.AF_INET,
                                             socket.SOCK_DGRAM)
        self._rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._rx_sock.bind(("", self.upstream_port))
        self._rx_sock.settimeout(0.5)
        self._tx_sock = self._socket_factory(socket.AF_INET,
                                             socket.SOCK_DGRAM)
        self._threads = [
            threading.Thread(target=self._rx_loop, daemon=True,
                             name="direct-rx"),
            threading.Thread(target=self._tx_loop, daemon=True,
                             name="direct-tx"),
        ]
        if self.enable_discovery:
            try:
                self._disc_sock = self._socket_factory(
                    socket.AF_INET, socket.SOCK_DGRAM)
                self._disc_sock.setsockopt(socket.SOL_SOCKET,
                                           socket.SO_REUSEADDR, 1)
                self._disc_sock.bind(("", self.discovery_port))
                self._disc_sock.settimeout(0.5)
                self._threads.append(threading.Thread(
                    target=self._discovery_loop, daemon=True,
                    name="direct-discovery"))
            except OSError as exc:
                # Discovery is a convenience; manual IP still works.
                self.stats["error"] = f"discovery bind failed: {exc}"
                self._disc_sock = None
        for t in self._threads:
            t.start()
        self.stats["running"] = True
        if self.esp32_ip:
            self.send_hello()
        self._notify()
        return self.stats

    def stop(self):
        self._stop.set()
        with self._tx_cond:
            self._tx_cond.notify_all()
        for sock in (self._rx_sock, self._tx_sock, self._disc_sock):
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
        self._rx_sock = self._tx_sock = self._disc_sock = None
        self._threads = []
        with self._in_lock:
            self._in16.clear()
        self._packetizer.clear()
        with self._tx_cond:
            self._tx_queue.clear()
        self.stats["running"] = False
        self.stats["downstream_queued"] = 0
        self.stats["downstream_queued_ms"] = 0
        self._notify()
        return self.stats

    def set_mic_sensitivity(self, value) -> dict:
        """Live-apply 麦克风灵敏度 (0-100) to the upstream gate/AGC."""
        settings = self._processor.set_sensitivity(value)
        self.stats["mic_sensitivity"] = settings["sensitivity"]
        self._notify()
        return settings

    @property
    def mic_sensitivity(self) -> int:
        return self._processor.sensitivity

    def set_esp32_ip(self, ip: str):
        self.esp32_ip = (ip or "").strip()
        self.stats["esp32_ip"] = self.esp32_ip
        if self.running and self.esp32_ip:
            self.send_hello()
        self._notify()

    def send_hello(self):
        """Teach the firmware our IP so upstream audio can start."""
        if not self.esp32_ip or self._tx_sock is None:
            return False
        try:
            self._tx_sock.sendto(HELLO, (self.esp32_ip,
                                         self.downstream_port))
        except OSError as exc:
            self.stats["error"] = f"hello failed: {exc}"
            return False
        self.stats["hello_sent"] += 1
        return True

    # -- upstream: ESP32 mic -> RVC ----------------------------------
    def handle_upstream_packet(self, data: bytes, addr=None) -> bool:
        """Process one 8768 datagram.  Returns True if accepted."""
        decoded = decode_packet(data)
        if decoded is None:
            return False
        seq, pcm48 = decoded
        if addr and addr[0] and not self.esp32_ip:
            self.esp32_ip = addr[0]
            self.stats["esp32_ip"] = self.esp32_ip
        if self._last_up_seq is not None:
            diff = (seq - (self._last_up_seq + 1)) & 0xFFFFFFFF
            if diff >= 0x80000000:        # old / duplicate / reordered
                self.stats["upstream_dup"] += 1
                return False
            if diff:
                if diff > 100:            # ESP32 restarted: resync
                    self._last_up_seq = None
                    self._processor.reset()
                    self._decimator.reset()
                    self._suppressor.reset()
                else:
                    self.stats["upstream_lost"] += diff
                    # Keep RVC timing honest: fill the gap with
                    # silence instead of compressing time.  Routed
                    # through the FIR decimator (not raw 16k zeros)
                    # so filter state/time alignment survive and the
                    # gap edges decay instead of clicking.
                    silence48 = b"\x00\x00" * (SAMPLES_PER_PKT * diff)
                    with self._in_lock:
                        self._in16 += self._suppressor.process(
                            self._decimator.process(silence48))
        self._last_up_seq = seq
        self.stats["upstream_rx"] += 1
        self.stats["last_upstream_at"] = time.monotonic()
        pcm48 = self._processor.process(pcm48)
        self.stats["upstream_rms_db"] = round(self._processor.last_rms_db, 1)
        if self.upstream_tap is not None:
            try:
                self.upstream_tap(pcm48)
            except Exception:
                pass
        with self._in_lock:
            self._in16 += self._suppressor.process(
                self._decimator.process(pcm48))
            block = self.block_samples_16k * 2
            blocks = []
            while len(self._in16) >= block:
                blocks.append(bytes(self._in16[:block]))
                del self._in16[:block]
        for pcm16 in blocks:
            self._rvc_seq += 1
            self.rvc.send_audio(pcm16, self._rvc_seq, WIRE_IN_RATE)
            self.stats["rvc_blocks_sent"] += 1
        return True

    def _rx_loop(self):
        while not self._stop.is_set():
            try:
                data, addr = self._rx_sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                self.handle_upstream_packet(data, addr)
            except Exception as exc:  # RVC send failure etc: surface it
                self.stats["error"] = f"upstream: {exc}"

    def _discovery_loop(self):
        while not self._stop.is_set():
            try:
                data, _addr = self._disc_sock.recvfrom(256)
            except socket.timeout:
                continue
            except OSError:
                break
            ip = parse_discovery(data)
            if ip and ip != self.esp32_ip:
                self.set_esp32_ip(ip)
            elif ip and self.stats["upstream_rx"] == 0:
                self.send_hello()  # keep rendezvous until audio flows

    # -- downstream: RVC -> ESP32 ------------------------------------
    def _track_passthrough(self, meta: dict):
        """Sustained-passthrough detection over AUDIO_OUT frames.

        A frame looks like passthrough when the engine mode is
        known and not "rvc", or inference_ms < 2 (real RVC blocks
        take teens of ms; passthrough is near-instant).  After
        ``passthrough_frame_threshold`` consecutive such frames,
        ``on_passthrough(reason)`` fires once; a healthy frame
        resets the streak and re-arms.  Frames with neither signal
        (old server) neither advance nor reset the streak.
        """
        status = meta.get("engine_status") or {}
        mode = ""
        reason = ""
        if isinstance(status, dict) and status:
            mode = str(status.get("mode") or "")
            reason = str(status.get("reason") or "")
        inference_ms = meta.get("inference_ms")
        try:
            inference_ms = (float(inference_ms)
                            if inference_ms is not None else None)
        except (TypeError, ValueError):
            inference_ms = None
        bad = bool((mode and mode != "rvc")
                   or (inference_ms is not None and inference_ms < 2.0))
        healthy = bool((mode == "rvc"
                        and (inference_ms is None or inference_ms >= 2.0))
                       or (not mode and inference_ms is not None
                           and inference_ms >= 2.0))
        if healthy:
            self._passthrough_streak = 0
            self._passthrough_notified = False
            self.stats["passthrough_streak"] = 0
            self.stats["passthrough_suspected"] = False
            self.stats["passthrough_reason"] = ""
            return
        if not bad:
            return
        self._passthrough_streak += 1
        self.stats["passthrough_streak"] = self._passthrough_streak
        if (self._passthrough_streak >= self.passthrough_frame_threshold
                and not self._passthrough_notified):
            self._passthrough_notified = True
            detail = reason or self.stats.get("engine_reason") or ""
            message = (
                f"疑似直通假变声: 连续 {self._passthrough_streak} 帧 "
                f"engine_mode={mode or self.stats.get('engine_mode') or '?'}"
                f", inference_ms={inference_ms}")
            if detail:
                message += f"; 服务端原因: {detail}"
            self.stats["passthrough_suspected"] = True
            self.stats["passthrough_reason"] = message
            callback = self.on_passthrough
            if callback is not None:
                try:
                    callback(message)
                except Exception:
                    pass        # UI callback must not break audio

    def on_audio(self, meta: dict, pcm: bytes):
        """RVCClient.on_audio callback (receiver thread)."""
        meta = meta or {}
        if meta.get("inference_ms") is not None:
            self.stats["inference_ms"] = float(meta["inference_ms"])
        status = meta.get("engine_status") or {}
        if isinstance(status, dict) and status:
            self.stats["engine_mode"] = str(status.get("mode") or "")
            self.stats["engine_reason"] = str(status.get("reason") or "")
            self.stats["model"] = str(status.get("model") or "")
        self._track_passthrough(meta)
        rate = int(meta.get("sample_rate") or WIRE_OUT_RATE)
        self.stats["output_sample_rate"] = rate
        pcm48 = self._downstream.process(
            self._out_resampler.process(pcm, rate, ESP_RATE))
        packets = self._packetizer.feed(pcm48)
        if packets:
            with self._tx_cond:
                self._tx_queue.extend(packets)
                # Latency guard: cap 30 packets = 300 ms; a 1 s cap
                # let delay build past a second in live test.
                excess = len(self._tx_queue) - TX_QUEUE_CAP
                if excess > 0:
                    del self._tx_queue[:excess]
                    self.stats["downstream_dropped"] += excess
                self.stats["downstream_queued"] = len(self._tx_queue)
                self.stats["downstream_queued_ms"] = (
                    len(self._tx_queue) * 10)
                self._tx_cond.notify_all()

    def _tx_loop(self):
        """Paced sender: one 10 ms packet per 10 ms (build-128 lesson:
        bursty sending starves/overfills the ESP32 ring buffer)."""
        next_at = None
        while not self._stop.is_set():
            with self._tx_cond:
                while not self._tx_queue and not self._stop.is_set():
                    self._tx_cond.wait(timeout=0.5)
                    next_at = None  # idle gap: restart pacing clock
                if self._stop.is_set():
                    return
                chunk = self._tx_queue.pop(0)
                queued = len(self._tx_queue)
                self.stats["downstream_queued"] = queued
                self.stats["downstream_queued_ms"] = queued * 10
            if not self.esp32_ip:
                continue  # nowhere to send yet; drop rather than stall
            now = time.perf_counter()
            if next_at is None or next_at < now - 0.05:
                next_at = now
            delay = next_at - now
            if delay > 0:
                time.sleep(delay)
            # Drain backlog slightly faster than realtime; ESP32
            # ring absorbs 9 ms pacing, queue returns to target.
            interval = 0.009 if queued > TX_FAST_THRESHOLD else 0.010
            next_at += interval
            try:
                self._tx_sock.sendto(encode_packet(self._down_seq, chunk),
                                     (self.esp32_ip,
                                      self.downstream_port))
            except OSError as exc:
                self.stats["error"] = f"downstream: {exc}"
                continue
            self._down_seq = (self._down_seq + 1) & 0xFFFFFFFF
            self.stats["downstream_tx"] += 1
            self.stats["last_downstream_at"] = time.monotonic()

    def _notify(self):
        if self.on_status:
            try:
                self.on_status(dict(self.stats))
            except Exception:
                pass
