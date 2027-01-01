import math
import socket
import struct
import sys
import time
import unittest
from array import array
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from client.direct_mode import (
    DirectModeCore, DownstreamProcessor, FirDecimator48To16, HELLO,
    PKT_BYTES, Packetizer, UpstreamProcessor, decode_packet,
    encode_packet, mic_sensitivity_settings, parse_discovery,
    SpectralSuppressor16k, upstream_eq_filters,
    resample_32k_to_48k,
    resample_48k_to_16k, resample_int16)


def pcm(samples):
    return array("h", samples).tobytes()


class FakeRVC:
    def __init__(self):
        self.sent = []          # (pcm, seq, rate)

    def send_audio(self, pcm_bytes, seq, sample_rate):
        self.sent.append((pcm_bytes, seq, sample_rate))


class FakeSocket:
    def __init__(self):
        self.sent = []
        self.bound = None
        self.closed = False

    def setsockopt(self, *a):
        pass

    def bind(self, addr):
        self.bound = addr

    def settimeout(self, _t):
        pass

    def sendto(self, data, addr):
        self.sent.append((data, addr))
        return len(data)

    def recvfrom(self, _n):
        raise socket.timeout

    def close(self):
        self.closed = True


class TestPackets(unittest.TestCase):
    def test_roundtrip(self):
        data = encode_packet(0x01020304, pcm([7] * 480))
        self.assertEqual(len(data), PKT_BYTES)
        seq, payload = decode_packet(data)
        self.assertEqual(seq, 0x01020304)
        self.assertEqual(payload, pcm([7] * 480))

    def test_encode_rejects_wrong_size(self):
        with self.assertRaises(ValueError):
            encode_packet(0, b"\x00\x00")

    def test_decode_rejects_malformed(self):
        self.assertIsNone(decode_packet(b"RVCH"))
        self.assertIsNone(decode_packet(b""))

    def test_discovery_prefix_is_direct_only(self):
        self.assertEqual(parse_discovery(b"RVCDIRECT 192.168.1.10"),
                         "192.168.1.10")
        # Bridge board must never be adopted by direct mode.
        self.assertIsNone(parse_discovery(b"RVCBRIDGE 192.168.1.10"))
        self.assertIsNone(parse_discovery(b"RVCDIRECT not-an-ip"))
        self.assertIsNone(parse_discovery(b"garbage"))


class TestResample(unittest.TestCase):
    def test_48k_to_16k_fir_decimates(self):
        # FIR anti-alias (not the old 3-tap average): output count
        # is exactly 1/3, a constant settles to itself (DC gain 1),
        # and the causal filter ramps in over its ~1 ms span.
        out = resample_48k_to_16k(pcm([900] * 4800))
        vals = array("h", out).tolist()
        self.assertEqual(len(vals), 1600)
        self.assertLess(abs(vals[0]), 100)       # zero-history ramp-in
        self.assertEqual(vals[-1], 900)

    def test_fir_kills_above_nyquist_hiss_passes_speech_band(self):
        def out_rms(freq):
            dec = FirDecimator48To16()
            sig = [int(10000 * math.sin(2 * math.pi * freq * i / 48000))
                   for i in range(4800)]
            vals = []
            for k in range(10):
                vals += array(
                    "h", dec.process(pcm(sig[k * 480:(k + 1) * 480]))
                ).tolist()
            tail = vals[200:]
            return math.sqrt(sum(v * v for v in tail) / len(tail))

        # 1 kHz speech band passes ~unchanged; 12 kHz hiss (above
        # the 8 kHz output Nyquist) is removed before decimation
        # instead of aliasing back as sizzle.
        self.assertGreater(out_rms(1000), 6000)
        self.assertLess(out_rms(12000), 200)

    def test_fir_state_carries_across_packets(self):
        # Packetised feeding equals one-shot feeding: no edge
        # transient every 10 ms.
        sig = pcm([int(5000 * math.sin(i / 7))
                   for i in range(4800)])
        dec = FirDecimator48To16()
        chunked = b"".join(
            dec.process(sig[k * 960:(k + 1) * 960]) for k in range(10))
        self.assertEqual(chunked, resample_48k_to_16k(sig))

    def test_48k_packet_to_16k_length(self):
        out = resample_48k_to_16k(pcm([100] * 480))
        self.assertEqual(len(out), 160 * 2)

    def test_32k_to_48k_length_and_interpolation(self):
        out = resample_32k_to_48k(pcm([0, 300, 600, 900]))
        self.assertEqual(len(out), 6 * 2)          # 4 * 3/2
        vals = array("h", out).tolist()
        self.assertEqual(vals[0], 0)
        self.assertEqual(vals[1], 200)             # 1/3 towards 300
        self.assertEqual(vals[3], 600)

    def test_resample_int16_dispatch(self):
        self.assertEqual(resample_int16(pcm([1, 2]), 48000, 48000),
                         pcm([1, 2]))
        # Generic rates now supported (1227 tgt_sr may be 40k/48k).
        self.assertEqual(len(resample_int16(pcm([1] * 441), 44100, 48000)), 960)
        with self.assertRaises(ValueError):
            resample_int16(pcm([1]), 0, 48000)


class TestPacketizer(unittest.TestCase):
    def test_accumulates_and_keeps_remainder(self):
        pk = Packetizer()
        self.assertEqual(pk.feed(pcm([1] * 300)), [])
        packets = pk.feed(pcm([2] * 300))
        self.assertEqual(len(packets), 1)
        self.assertEqual(len(packets[0]), 960)
        self.assertEqual(pk.buffered_bytes, 120 * 2)


class TestCore(unittest.TestCase):
    def _core(self, **kw):
        kw.setdefault("enable_discovery", False)
        return DirectModeCore(FakeRVC(), **kw)

    def test_upstream_accumulates_to_sample_length_blocks(self):
        core = self._core(sample_length=0.1)   # 1600 samples @16k
        # Each packet -> 160 samples @16k, so 10 packets = 1 block.
        for seq in range(9):
            self.assertTrue(core.handle_upstream_packet(
                encode_packet(seq, pcm([100] * 480)),
                ("192.168.1.10", 8768)))
        self.assertEqual(core.rvc.sent, [])
        core.handle_upstream_packet(encode_packet(9, pcm([100] * 480)),
                                    ("192.168.1.10", 8768))
        # Spectral suppressor buffers one 16 ms window; one more
        # packet flushes the first full block.
        for seq in (10, 11):
            core.handle_upstream_packet(
                encode_packet(seq, pcm([100] * 480)),
                ("192.168.1.10", 8768))
        self.assertEqual(len(core.rvc.sent), 1)
        sent_pcm, sent_seq, rate = core.rvc.sent[0]
        self.assertEqual((len(sent_pcm), sent_seq, rate), (3200, 1, 16000))
        self.assertEqual(core.esp32_ip, "192.168.1.10")  # learned
        self.assertEqual(core.stats["upstream_rx"], 12)

    def test_upstream_loss_fills_silence_and_dup_dropped(self):
        core = self._core(sample_length=0.01)  # 160 samples = 1 packet
        core.handle_upstream_packet(encode_packet(0, pcm([500] * 480)))
        core.handle_upstream_packet(encode_packet(0, pcm([500] * 480)))
        self.assertEqual(core.stats["upstream_dup"], 1)
        core.handle_upstream_packet(encode_packet(3, pcm([500] * 480)))
        self.assertEqual(core.stats["upstream_lost"], 2)
        # Flush suppressor lag; 1 real + 2 silence + 1 real blocks
        # (plus flush packets) reach RVC, in order.
        for seq in (4, 5):
            core.handle_upstream_packet(
                encode_packet(seq, pcm([500] * 480)))
        self.assertGreaterEqual(len(core.rvc.sent), 4)
        fill = array("h", core.rvc.sent[2][0]).tolist()
        self.assertLessEqual(max(abs(v) for v in fill), 50)  # gap decay

    def test_on_audio_packetizes_32k_to_48k(self):
        core = self._core()
        core.on_audio({"sample_rate": 32000}, pcm([100] * 320))  # 10 ms
        self.assertEqual(core.stats["downstream_queued"], 1)
        core.on_audio({}, pcm([100] * 160))     # default 32k, 5 ms
        self.assertEqual(core.stats["downstream_queued"], 1)
        core.on_audio({}, pcm([100] * 160))
        self.assertEqual(core.stats["downstream_queued"], 2)

    def test_start_hello_and_paced_downstream_with_fake_sockets(self):
        sockets = []

        def factory(*_a):
            s = FakeSocket()
            sockets.append(s)
            return s

        core = DirectModeCore(FakeRVC(), esp32_ip="192.168.1.10",
                              enable_discovery=False,
                              socket_factory=factory)
        core.start()
        try:
            tx = sockets[1]
            self.assertEqual(tx.sent[0],
                             (HELLO, ("192.168.1.10", 8766)))
            core.on_audio({"sample_rate": 32000}, pcm([100] * 3200))
            deadline = time.time() + 2
            while core.stats["downstream_tx"] < 10 and time.time() < deadline:
                time.sleep(0.01)
            self.assertEqual(core.stats["downstream_tx"], 10)
            audio = [d for d, _ in tx.sent[1:]]
            self.assertTrue(all(len(d) == PKT_BYTES for d in audio))
            seqs = [struct.unpack_from("<I", d)[0] for d in audio]
            self.assertEqual(seqs, list(range(10)))
        finally:
            core.stop()
        self.assertFalse(core.stats["running"])


if __name__ == "__main__":
    unittest.main()


class TestUpstreamProcessor(unittest.TestCase):
    def test_dc_offset_removed_and_gated(self):
        from client.direct_mode import UpstreamProcessor
        proc = UpstreamProcessor()
        out = b""
        for _ in range(50):  # constant DC = INMP441 offset/hiss floor
            out = proc.process(pcm([4000] * 480))
        samples = array("h"); samples.frombytes(out)
        self.assertLess(max(abs(v) for v in samples), 200)

    def test_gate_silences_hiss_keeps_speech(self):
        import math
        from client.direct_mode import UpstreamProcessor
        proc = UpstreamProcessor()
        hiss = pcm([int(60 * math.sin(i / 3)) for i in range(480)])
        out = b""
        for _ in range(30):
            out = proc.process(hiss)
        samples = array("h"); samples.frombytes(out)
        self.assertLess(max(abs(v) for v in samples), 20)
        speech = pcm([int(8000 * math.sin(i / 5)) for i in range(480)])
        for _ in range(10):
            out = proc.process(speech)
        samples = array("h"); samples.frombytes(out)
        self.assertGreater(max(abs(v) for v in samples), 3000)

    def test_on_audio_stats_engine(self):
        core = DirectModeCore(FakeRVC(), esp32_ip="192.168.1.10",
                              enable_discovery=False)
        core.on_audio({"sample_rate": 32000, "inference_ms": 12.5,
                       "engine_status": {"mode": "passthrough",
                                         "reason": "x", "model": "m"}},
                      pcm([0] * 320))
        self.assertEqual(core.stats["inference_ms"], 12.5)
        self.assertEqual(core.stats["engine_mode"], "passthrough")
        self.assertEqual(core.stats["model"], "m")


class TestSizzleHygiene(unittest.TestCase):
    def test_upstream_gain_0p7_headroom(self):
        proc = UpstreamProcessor()
        speech = pcm([int(8000 * math.sin(i / 5)) for i in range(480)])
        out = b""
        for _ in range(20):
            out = proc.process(speech)
        peak = max(abs(v) for v in array("h", out).tolist())
        # 0.7 gain: clearly below the 8000 input peak, still speech.
        self.assertGreater(peak, 2000)
        self.assertLess(peak, 8000 * 0.8)


    def test_gate_opens_for_quiet_distant_speech(self):
        # Amplitude 300 sine: RMS ~-44 dBFS... use 150 (~-50dB peak,
        # RMS -53) borderline; 250 opens with new -50 threshold.
        proc = UpstreamProcessor()
        quiet = pcm([int(250 * math.sin(i / 5)) for i in range(480)])
        out = b""
        for _ in range(60):
            out = proc.process(quiet)
        peak = max(abs(v) for v in array("h", out).tolist())
        self.assertGreater(peak, 170)  # AGC lifting (slow, no pump)
        for _ in range(240):
            out = proc.process(quiet)
        peak = max(abs(v) for v in array("h", out).tolist())
        self.assertGreater(peak, 250)  # AGC lifts distant speech

    def test_gate_attack_release_smoothed(self):
        proc = UpstreamProcessor()
        speech = pcm([int(8000 * math.sin(i / 5)) for i in range(480)])
        first = array("h", proc.process(speech)).tolist()
        # Attack ramps from zero, no instant full-gain step.
        self.assertLess(max(abs(v) for v in first[:8]), 500)
        for _ in range(20):
            proc.process(speech)
        # Below close threshold: after the hold, gain decays
        # gradually over packets instead of chopping to zero.
        hiss = pcm([int(30 * math.sin(i / 5)) for i in range(480)])
        peaks = []
        for _ in range(80):
            out = array("h", proc.process(hiss)).tolist()
            peaks.append(max(abs(v) for v in out))
        self.assertGreater(peaks[40], 0)          # release tail
        self.assertLess(peaks[60], peaks[40])     # decaying
        self.assertLess(peaks[-1], 5)             # eventually silent

    def test_downstream_soft_limiter(self):
        dp = DownstreamProcessor()
        out = array("h", dp.process(pcm([10000] * 480))).tolist()
        self.assertEqual(out[-1], 10000)          # below knee: exact
        out = array("h", dp.process(pcm([32767] * 480))).tolist()
        self.assertLess(out[-1], 32767)           # peaks softened
        self.assertGreater(out[-1], int(0.8 * 32768))
        self.assertLess(out[-1], int(0.86 * 32768))  # ceiling
        out = array("h", dp.process(pcm([-32768] * 480))).tolist()
        self.assertGreater(out[-1], -32768)

    def test_downstream_chunk_edge_crossfade(self):
        dp = DownstreamProcessor()
        dp.process(pcm([10000] * 480))
        out = array("h", dp.process(pcm([-10000] * 480))).tolist()
        self.assertEqual(len(out), 480)           # no length change
        self.assertGreater(out[0], 9000)          # starts at prev level
        max_step = max(abs(out[i + 1] - out[i])
                       for i in range(len(out) - 1))
        self.assertLess(max_step, 1000)           # no 20000 click step
        self.assertEqual(out[-1], -10000)         # settles to chunk


class TestPassthroughDetection(unittest.TestCase):
    def _core(self, fired, **kw):
        return DirectModeCore(
            FakeRVC(), esp32_ip="192.168.1.10", enable_discovery=False,
            on_passthrough=fired.append, **kw)

    def _frame(self, core, mode="passthrough", ms=0.3, reason="boom"):
        core.on_audio(
            {"sample_rate": 32000, "inference_ms": ms,
             "engine_status": {"mode": mode, "reason": reason,
                               "model": "m"}},
            pcm([0] * 320))

    def test_fires_once_after_20_sustained_frames(self):
        fired = []
        core = self._core(fired)
        for _ in range(19):
            self._frame(core)
        self.assertEqual(fired, [])
        self.assertFalse(core.stats["passthrough_suspected"])
        self._frame(core)                          # 20th
        self.assertEqual(len(fired), 1)
        self.assertIn("boom", fired[0])            # server reason kept
        self.assertTrue(core.stats["passthrough_suspected"])
        for _ in range(30):                        # same episode
            self._frame(core)
        self.assertEqual(len(fired), 1)            # fired once only

    def test_healthy_frame_rearms_and_resets_streak(self):
        fired = []
        core = self._core(fired)
        for _ in range(19):
            self._frame(core)
        self._frame(core, mode="rvc", ms=15.0)     # healthy resets
        self.assertEqual(core.stats["passthrough_streak"], 0)
        for _ in range(19):
            self._frame(core)
        self.assertEqual(fired, [])
        self._frame(core)
        self.assertEqual(len(fired), 1)
        self._frame(core, mode="rvc", ms=15.0)     # re-arm
        self.assertFalse(core.stats["passthrough_suspected"])
        for _ in range(20):
            self._frame(core)
        self.assertEqual(len(fired), 2)            # second episode

    def test_fast_inference_alone_counts_as_passthrough(self):
        # Mode claims rvc but inference_ms < 2 sustained: still
        # reported (near-instant blocks are not real RVC).
        fired = []
        core = self._core(fired)
        for _ in range(20):
            self._frame(core, mode="rvc", ms=0.5, reason="")
        self.assertEqual(len(fired), 1)
        self.assertIn("inference_ms=0.5", fired[0])

    def test_no_signal_frames_do_not_fire(self):
        fired = []
        core = self._core(fired)
        for _ in range(30):
            core.on_audio({"sample_rate": 32000}, pcm([0] * 320))
        self.assertEqual(fired, [])
        self.assertEqual(core.stats["passthrough_streak"], 0)

    def test_callback_assignable_after_construction(self):
        fired = []
        core = DirectModeCore(FakeRVC(), enable_discovery=False,
                              passthrough_frame_threshold=3)
        core.on_passthrough = fired.append         # UI wiring style
        for _ in range(3):
            self._frame(core)
        self.assertEqual(len(fired), 1)


class TestAdapterWarmupDiagnostics(unittest.TestCase):
    """Warmup failure must survive in status; warmup f0 follows the
    client's last config (astraf0-only packages).  No torch needed:
    pipeline construction/inference are faked."""

    def _engine(self, infer):
        import numpy as np  # noqa: F401  (adapter dependency)
        from types import SimpleNamespace
        from server.rvc_engine_adapter import RVCPackageEngine
        engine = RVCPackageEngine(package_root="")
        engine._ensure_loaded = lambda: setattr(
            engine, "_pipeline_cls", object)
        engine._construct_pipeline = lambda m, i: SimpleNamespace(
            tgt_sr=32000)
        engine._infer_chunk = infer
        return engine

    def test_warmup_failure_preserved_with_astraf0(self):
        seen = []

        def boom(pcm_bytes, config, sr, out_rate):
            seen.append(config.get("f0_method"))
            raise RuntimeError("astraf0 boom")

        engine = self._engine(boom)
        engine.note_config({"f0_method": "astraf0"})
        engine._set_model_locked("/tmp/model.pth", None)
        status = engine.status()
        self.assertEqual(seen, ["astraf0"])        # not fcpe
        self.assertEqual(status["mode"], "rvc")    # until real chunk
        self.assertEqual(status["warmup_f0_method"], "astraf0")
        self.assertIn("astraf0 boom", status["warmup_error"])
        self.assertIn("预热失败", status["reason"])  # not overwritten
        self.assertFalse(status["inference_verified"])

    def test_warmup_success_fcpe_by_default(self):
        import numpy as np
        seen = []

        def ok(pcm_bytes, config, sr, out_rate):
            seen.append(config.get("f0_method"))
            return np.ones(1600, dtype=np.float32) * 0.1

        engine = self._engine(ok)
        engine._set_model_locked("/tmp/model.pth", None)
        status = engine.status()
        self.assertEqual(set(seen), {"fcpe"})
        self.assertIsNone(status["warmup_error"])
        self.assertTrue(status["inference_verified"])

    def test_real_success_clears_warmup_error_failure_flips(self):
        import numpy as np

        def boom(*a):
            raise RuntimeError("warmup boom")

        engine = self._engine(boom)
        engine.note_config({"f0_method": "astraf0"})
        engine._set_model_locked("/tmp/model.pth", None)
        self.assertIsNotNone(engine.status()["warmup_error"])
        engine._infer_chunk = lambda *a: np.ones(
            3200, dtype=np.float32) * 0.1
        _out, stats = engine.process_audio(
            b"\x00\x00" * 1600, {"f0_method": "astraf0"}, 16000)
        self.assertIsNone(engine.status()["warmup_error"])
        self.assertEqual(stats["engine_status"]["mode"], "rvc")

        def fail(*a):
            raise RuntimeError(
                "pipeline.infer 失败 (f0_method=astraf0): nope")

        engine._infer_chunk = fail
        _out, stats = engine.process_audio(
            b"\x00\x00" * 1600, {"f0_method": "astraf0"}, 16000)
        self.assertEqual(stats["engine_status"]["mode"], "passthrough")
        self.assertIn("f0_method=astraf0",
                      stats["engine_status"]["reason"])


class TestAudioOutEngineStatus(unittest.TestCase):
    def test_engine_status_forwarded_in_audio_out_meta(self):
        import threading
        from types import SimpleNamespace
        from server.rvc_server import RVCRequestHandler, _PipelineStats

        class FakeEngine:
            name = "fake"

            def process_audio(self, pcm_bytes, config, sample_rate):
                return b"\x00\x00" * 320, {
                    "sample_rate": 32000, "inference_ms": 0.3,
                    "input_rms_db": -20.0,
                    "engine_status": {"mode": "passthrough",
                                      "reason": "boom", "model": "m"}}

        handler = RVCRequestHandler.__new__(RVCRequestHandler)
        handler.server = SimpleNamespace(
            engine=FakeEngine(), last_output_mono=0.0,
            is_current_session=lambda h: True)
        handler._pipe = _PipelineStats()
        frames = []
        handler._out_q = SimpleNamespace(
            put_audio=lambda frame: frames.append(frame) or [])
        handler._stop = threading.Event()
        handler.audio_frames = 0
        handler.session_id = 1
        handler.peer = "test"
        handler.last_inference_ms = 0.0
        handler.last_output_sample_rate = 32000
        handler._process_audio_job({
            "meta": {"seq": 7}, "binary": b"\x00\x00" * 160,
            "sample_rate": 16000, "config": {}, "duration_ms": 10,
            "receive_mono": time.perf_counter(),
            "queue_enter_mono": time.perf_counter()})
        self.assertEqual(len(frames), 1)
        meta = frames[0]["meta"]
        self.assertEqual(meta["engine_status"]["mode"], "passthrough")
        self.assertEqual(meta["engine_status"]["reason"], "boom")
        self.assertEqual(meta["input_rms_db"], -20.0)


class TestLatencyAndRates(unittest.TestCase):
    def _core(self, **kw):
        kw.setdefault("enable_discovery", False)
        return DirectModeCore(FakeRVC(), **kw)

    def test_queue_cap_30_packets_drops_oldest(self):
        core = self._core()
        # 1 s at 32k -> 100 packets; cap keeps newest 30.
        core.on_audio({"sample_rate": 32000}, pcm([100] * 32000))
        self.assertEqual(core.stats["downstream_queued"], 30)
        self.assertEqual(core.stats["downstream_queued_ms"], 300)
        self.assertEqual(core.stats["downstream_dropped"], 70)

    def test_meta_rate_40k_and_48k_not_stretched(self):
        for rate, n in ((40000, 4000), (48000, 4800), (32000, 3200)):
            core = self._core()
            core.on_audio({"sample_rate": rate}, pcm([100] * n))  # 100ms
            self.assertEqual(core.stats["output_sample_rate"], rate)
            # 100 ms -> ~10 packets regardless of source rate.
            self.assertIn(core.stats["downstream_queued"], (9, 10))

    def test_resample_int16_generic_rates(self):
        self.assertEqual(len(resample_int16(pcm([0] * 400), 40000, 48000)), 960)
        self.assertEqual(len(resample_int16(pcm([0] * 480), 48000, 48000)), 960)


class TestMicSensitivity(unittest.TestCase):
    def test_mapping_endpoints_and_default(self):
        lo = mic_sensitivity_settings(0)
        self.assertEqual((lo["open_db"], lo["close_db"]), (-32.0, -38.0))
        self.assertEqual(lo["agc_target_db"], -26.0)
        self.assertEqual(lo["agc_max_gain"], 1.0)   # no lift at 0
        self.assertEqual(lo["gain"], 0.3)
        mid = mic_sensitivity_settings(50)
        self.assertEqual((mid["open_db"], mid["close_db"]), (-46.0, -52.0))
        self.assertEqual(mid["agc_target_db"], -21.0)
        self.assertEqual(mid["agc_max_gain"], 2.5)
        self.assertEqual(mid["gain"], 0.55)
        hi = mic_sensitivity_settings(100)
        self.assertEqual((hi["open_db"], hi["close_db"]), (-60.0, -66.0))
        self.assertEqual(hi["agc_target_db"], -16.0)
        self.assertEqual(hi["agc_max_gain"], 4.0)
        self.assertEqual(hi["gain"], 0.8)
        # Clamped / garbage-safe.
        self.assertEqual(mic_sensitivity_settings(999)["sensitivity"], 100)
        self.assertEqual(mic_sensitivity_settings(-5)["sensitivity"], 0)
        self.assertEqual(mic_sensitivity_settings("x")["sensitivity"], 50)

    def test_sensitivity_changes_gate_reach(self):
        # Amplitude 120 sine: RMS ~-51.6 dBFS.  Opens at 100
        # (-58 threshold), stays expanded-down at 0 (-38).
        quiet = pcm([int(120 * math.sin(i / 5)) for i in range(480)])
        peaks = {}
        for sens in (0, 100):
            proc = UpstreamProcessor(sensitivity=sens)
            out = b""
            for _ in range(40):
                out = proc.process(quiet)
            peaks[sens] = max(abs(v) for v in array("h", out).tolist())
        self.assertGreater(peaks[100], 60)
        self.assertLess(peaks[0], peaks[100] // 3)

    def test_live_setter_and_core_passthrough(self):
        proc = UpstreamProcessor()
        proc.set_sensitivity(80)
        self.assertEqual(proc.sensitivity, 80)
        self.assertAlmostEqual(proc.OPEN_DB, -54.4)
        proc.reset()                       # sensitivity survives reset
        self.assertEqual(proc.sensitivity, 80)
        core = DirectModeCore(FakeRVC(), enable_discovery=False,
                              mic_sensitivity=30)
        self.assertEqual(core.mic_sensitivity, 30)
        core.set_mic_sensitivity(90)
        self.assertEqual(core.stats["mic_sensitivity"], 90)
        self.assertAlmostEqual(core._processor.OPEN_DB, -57.2)

    def test_expander_floor_not_hard_mute(self):
        # Very quiet hiss far below close: attenuated to the small
        # floor, not chopped to digital zero (room tone remains,
        # gate edges do not pump).
        proc = UpstreamProcessor(sensitivity=50)
        hiss = pcm([int(40 * math.sin(i / 3)) for i in range(480)])
        out = b""
        for _ in range(60):
            out = proc.process(hiss)
        peak = max(abs(v) for v in array("h", out).tolist())
        self.assertGreater(peak, 0)
        self.assertLess(peak, 8)

    def test_fir_presence_band_preserved(self):
        # 6.5 kHz presence: 7.4 kHz cutoff keeps it (was -1.8 dB
        # at the old 7.0 kHz cutoff); 12 kHz hiss still rejected.
        def out_rms(freq):
            dec = FirDecimator48To16()
            sig = [int(10000 * math.sin(2 * math.pi * freq * i / 48000))
                   for i in range(4800)]
            vals = []
            for k in range(10):
                vals += array(
                    "h", dec.process(pcm(sig[k * 480:(k + 1) * 480]))
                ).tolist()
            tail = vals[200:]
            return math.sqrt(sum(v * v for v in tail) / len(tail))
        self.assertGreater(out_rms(6500), 6000)   # ~-0.4 dB of 7071
        self.assertLess(out_rms(12000), 200)


class TestNoiseCleanup(unittest.TestCase):
    def test_eq_response_cuts_rumble_keeps_presence(self):
        eq = upstream_eq_filters()
        def resp(f):
            return sum(x.response_db(f, 48000) for x in eq)
        self.assertLess(resp(60), -12)        # rumble gone
        self.assertLess(resp(150), -4)        # boom tamed
        self.assertAlmostEqual(resp(1000), 0, delta=1.0)
        self.assertGreater(resp(4000), 2)     # presence lift

    def test_spectral_suppressor_reduces_noise_keeps_sine(self):
        import random
        random.seed(1)
        sup = SpectralSuppressor16k()
        noise = [random.gauss(0, 800) for _ in range(32000)]
        out = b""
        for k in range(0, 32000, 160):
            out += sup.process(pcm([int(v) for v in noise[k:k + 160]]))
        a = array("h", out).tolist()[-8000:]
        rms = math.sqrt(sum(v * v for v in a) / len(a))
        self.assertLess(rms, 800 * 0.88)      # noise reduced
        sig = [6000 * math.sin(2 * math.pi * 1000 * i / 16000)
               + random.gauss(0, 800) for i in range(16000)]
        out = b""
        for k in range(0, 16000, 160):
            out += sup.process(pcm([int(v) for v in sig[k:k + 160]]))
        a = array("h", out).tolist()[-8000:]
        rms = math.sqrt(sum(v * v for v in a) / len(a))
        self.assertAlmostEqual(rms, 6000 / math.sqrt(2), delta=350)

    def test_sensitivity_difference_obvious(self):
        # Same quiet speech: 0 barely passes, 100 clearly louder.
        quiet = pcm([int(400 * math.sin(2 * math.pi * 1000 * i / 48000))
                     for i in range(480)])
        peaks = {}
        for sens in (0, 50, 100):
            proc = UpstreamProcessor(sensitivity=sens)
            out = b""
            for _ in range(100):
                out = proc.process(quiet)
            peaks[sens] = max(abs(v) for v in array("h", out).tolist())
        self.assertLess(peaks[0], peaks[50] // 3)
        self.assertGreater(peaks[100], peaks[50] * 1.5)
