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


def resample_48k_to_16k(pcm: bytes) -> bytes:
    """Decimate 3:1 with a 3-tap average (cheap anti-alias).

    Input length should be a multiple of 3 samples (480-sample
    packets always are); a trailing partial group is averaged over
    what remains.
    """
    s = _samples(pcm)
    out = []
    for i in range(0, len(s), 3):
        group = s[i:i + 3]
        out.append(sum(group) / len(group))
    return _pcm(out)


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
    """Only the two direct-mode conversions; identity if rates match."""
    if src_rate == dst_rate:
        return bytes(pcm[:len(pcm) - len(pcm) % 2])
    if (src_rate, dst_rate) == (ESP_RATE, WIRE_IN_RATE):
        return resample_48k_to_16k(pcm)
    if (src_rate, dst_rate) == (WIRE_OUT_RATE, ESP_RATE):
        return resample_32k_to_48k(pcm)
    raise ValueError(f"unsupported resample {src_rate} -> {dst_rate}")


# ------------------------------------------------------- upstream cleanup
class UpstreamProcessor:
    """INMP441 cleanup at 48k: DC removal + noise gate.

    Raw INMP441 output carries a DC offset and constant hiss; fed
    straight to RVC/phone that reads as loud background noise even
    in silence.  One-pole highpass (~90 Hz) removes DC/rumble, then
    a gate with hysteresis, hold and per-sample gain fade silences
    below-threshold hiss without chopping speech onsets.
    Thresholds are RMS dBFS over each 10 ms packet.
    """
    HP_ALPHA = 0.9883          # ~90 Hz at 48 kHz
    OPEN_DB = -42.0            # gate opens above this RMS
    CLOSE_DB = -48.0           # ...and closes below this (hysteresis)
    HOLD_PACKETS = 15          # 150 ms hold after speech
    ATTACK = 0.02              # gain ramp per sample (~0.4 ms)
    RELEASE = 0.0008           # gain ramp per sample (~26 ms)

    def __init__(self, open_db=None, close_db=None):
        if open_db is not None:
            self.OPEN_DB = float(open_db)
        if close_db is not None:
            self.CLOSE_DB = float(close_db)
        self._x_prev = 0.0
        self._y_prev = 0.0
        self._gain = 0.0
        self._open = False
        self._hold = 0
        self.last_rms_db = -120.0

    def reset(self):
        self.__init__(self.OPEN_DB, self.CLOSE_DB)

    def process(self, pcm48: bytes) -> bytes:
        s = _samples(pcm48)
        if not s:
            return b""
        hp = []
        x_prev, y_prev = self._x_prev, self._y_prev
        a = self.HP_ALPHA
        for x in s:
            y = a * (y_prev + x - x_prev)
            hp.append(y)
            x_prev, y_prev = float(x), y
        self._x_prev, self._y_prev = x_prev, y_prev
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
        target = 1.0 if self._open else 0.0
        gain = self._gain
        out = []
        for v in hp:
            step = self.ATTACK if target > gain else self.RELEASE
            gain += max(-step, min(step, target - gain))
            out.append(v * gain)
        self._gain = gain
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
                 socket_factory=socket.socket):
        self.rvc = rvc_client
        self.esp32_ip = esp32_ip or ""
        self.sample_length = float(sample_length)
        self.upstream_port = int(upstream_port)
        self.downstream_port = int(downstream_port)
        self.discovery_port = int(discovery_port)
        self.enable_discovery = enable_discovery
        self.on_status = on_status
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

        self._processor = UpstreamProcessor()
        self.upstream_tap = None  # callable(pcm48 processed) for dry-voice record
        self._packetizer = Packetizer()
        self._tx_queue: list = []         # 480-sample PCM chunks
        self._tx_cond = threading.Condition()
        self._down_seq = 0

        self.stats = {
            "running": False, "esp32_ip": self.esp32_ip,
            "upstream_rx": 0, "upstream_lost": 0, "upstream_dup": 0,
            "rvc_blocks_sent": 0, "downstream_tx": 0,
            "downstream_queued": 0, "hello_sent": 0,
            "last_upstream_at": None, "last_downstream_at": None,
            "inference_ms": None, "engine_mode": "", "engine_reason": "",
            "model": "", "upstream_rms_db": None,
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
        self._notify()
        return self.stats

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
                else:
                    self.stats["upstream_lost"] += diff
                    # Keep RVC timing honest: fill the gap with
                    # silence at 16k instead of compressing time.
                    with self._in_lock:
                        self._in16 += b"\x00\x00" * (160 * diff)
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
            self._in16 += resample_48k_to_16k(pcm48)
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
        rate = int(meta.get("sample_rate") or WIRE_OUT_RATE)
        pcm48 = resample_int16(pcm, rate, ESP_RATE)
        packets = self._packetizer.feed(pcm48)
        if packets:
            with self._tx_cond:
                self._tx_queue.extend(packets)
                # Stale-audio guard: never queue >1 s; drop oldest.
                del self._tx_queue[:-100]
                self.stats["downstream_queued"] = len(self._tx_queue)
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
                self.stats["downstream_queued"] = len(self._tx_queue)
            if not self.esp32_ip:
                continue  # nowhere to send yet; drop rather than stall
            now = time.perf_counter()
            if next_at is None or next_at < now - 0.05:
                next_at = now
            delay = next_at - now
            if delay > 0:
                time.sleep(delay)
            next_at += SAMPLES_PER_PKT / ESP_RATE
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
