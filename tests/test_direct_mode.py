import socket
import struct
import sys
import time
import unittest
from array import array
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from client.direct_mode import (
    DirectModeCore, HELLO, PKT_BYTES, Packetizer, decode_packet,
    encode_packet, parse_discovery, resample_32k_to_48k,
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
    def test_48k_to_16k_decimates_and_averages(self):
        out = resample_48k_to_16k(pcm([0, 300, 600, 900, 900, 900]))
        self.assertEqual(array("h", out).tolist(), [300, 900])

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
        with self.assertRaises(ValueError):
            resample_int16(pcm([1]), 44100, 48000)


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
        self.assertEqual(len(core.rvc.sent), 1)
        sent_pcm, sent_seq, rate = core.rvc.sent[0]
        self.assertEqual((len(sent_pcm), sent_seq, rate), (3200, 1, 16000))
        self.assertEqual(core.esp32_ip, "192.168.1.10")  # learned
        self.assertEqual(core.stats["upstream_rx"], 10)

    def test_upstream_loss_fills_silence_and_dup_dropped(self):
        core = self._core(sample_length=0.01)  # 160 samples = 1 packet
        core.handle_upstream_packet(encode_packet(0, pcm([500] * 480)))
        core.handle_upstream_packet(encode_packet(0, pcm([500] * 480)))
        self.assertEqual(core.stats["upstream_dup"], 1)
        core.handle_upstream_packet(encode_packet(3, pcm([500] * 480)))
        self.assertEqual(core.stats["upstream_lost"], 2)
        # 1 real + 2 silence + 1 real blocks reach RVC, in order.
        self.assertEqual(len(core.rvc.sent), 4)
        self.assertEqual(core.rvc.sent[1][0], b"\x00\x00" * 160)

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
