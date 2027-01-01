"""1227 infer() arity: 4 args (no f0) vs old 5 args."""
import sys, types, unittest
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
from server.rvc_engine_adapter import (
    RVCPackageEngine, call_pipeline_infer, pipeline_infer_arity)

class P4:
    def __init__(self): self.calls=[]
    def infer(self, wav, block, skip, ret):
        self.calls.append((wav,block,skip,ret)); return "ok4"
class P5:
    def __init__(self): self.calls=[]
    def infer(self, wav, block, skip, ret, method):
        self.calls.append((wav,block,skip,ret,method)); return "ok5"
class PVar:
    def infer(self, *args): self.args=args; return "okv"

class TestArity(unittest.TestCase):
    def test_4_arg_omits_f0(self):
        p=P4(); self.assertEqual(pipeline_infer_arity(p),4)
        self.assertEqual(call_pipeline_infer(p,1,2,3,4,"astraf0"),"ok4")
        self.assertEqual(p.calls,[(1,2,3,4)])
    def test_5_arg_keeps_f0(self):
        p=P5(); self.assertEqual(pipeline_infer_arity(p),5)
        self.assertEqual(call_pipeline_infer(p,1,2,3,4,"rmvpe"),"ok5")
        self.assertEqual(p.calls,[(1,2,3,4,"rmvpe")])
    def test_varargs_keeps_5(self):
        p=PVar(); self.assertEqual(pipeline_infer_arity(p),5)
        call_pipeline_infer(p,1,2,3,4,"fcpe")
        self.assertEqual(p.args,(1,2,3,4,"fcpe"))
    def test_cached(self):
        p=P4(); pipeline_infer_arity(p)
        self.assertEqual(p._rvc_infer_arity,4)

class _FT:
    def __init__(s,a): s.arr=a
    def to(s,_d): return s

class TestInferChunk1227(unittest.TestCase):
    def _run(self, pipeline):
        fake=types.ModuleType("torch")
        fake.from_numpy=lambda a:_FT(a)
        saved=sys.modules.get("torch"); sys.modules["torch"]=fake
        try:
            e=RVCPackageEngine.__new__(RVCPackageEngine)
            e.package_root=""; e._buffer_16k=np.zeros(0,np.float32)
            e._sola_buffer=None; e._sola_key=None; e.index_path=None
            e._articulation_enabled=False; e._articulation_active=False
            e._pipeline=pipeline
            pcm=(np.full(4160,0.1)*32767).astype("<i2").tobytes()
            out=e._infer_chunk(pcm,{"crossfade":0.05,
                "sola_search_window":20,"extra_inference_time":1.4,
                "loudness_factor":1.0,"f0_method":"astraf0"},16000,16000)
            self.assertTrue(out.size)
        finally:
            if saved is None: sys.modules.pop("torch",None)
            else: sys.modules["torch"]=saved
    def test_chunk_4_arg(self):
        class P:
            tgt_sr=16000; device="cpu"; f0_up_key=0
            formant_shift=0.0; index_rate=0.0
            def infer(self,wav,block,skip,ret):
                return np.zeros(ret*160,np.float32)
        self._run(P())
    def test_chunk_5_arg(self):
        class P:
            tgt_sr=16000; device="cpu"; f0_up_key=0
            formant_shift=0.0; index_rate=0.0
            def infer(self,wav,block,skip,ret,method):
                assert method=="astraf0"
                return np.zeros(ret*160,np.float32)
        self._run(P())

if __name__=="__main__":
    unittest.main()
