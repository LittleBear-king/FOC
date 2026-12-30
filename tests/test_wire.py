import pathlib
import subprocess
import sys
import struct
import unittest
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/"tools"))
from pyfoc.wire import *

class TestWire(unittest.TestCase):
    def test_every_length(self):
        for n in range(241):
            f=Frame(STREAM,n,bytes((i*13+n)%256 for i in range(n)))
            self.assertEqual(Frame.decode(f.encode()[:-1]),f)
    def test_crc_and_resync(self):
        f=Frame(RPC,42,b"abc")
        bad=bytearray(f.encode());bad[-2]^=0x80 if bad[-2]!=0x80 else 0x40
        d=StreamDecoder();self.assertEqual(list(d.feed(bytes(bad)+b"x"*1000+b"\0"+f.encode())),[f])
        self.assertEqual(d.bad,2)
    def test_c_fixture(self):
        raw=subprocess.check_output([sys.argv[1],"--wire"])
        decoded=list(StreamDecoder().feed(raw))
        self.assertEqual(len(decoded),1)
        rows=records(decoded[0])
        self.assertEqual(len(rows),6);self.assertEqual(rows[0],(0,0,2,0,1.25,-2.5,0.,1.,0.,0.))
        self.assertEqual(rows[-1][0],20)

    def test_c_v2_loss(self):
        raw=subprocess.check_output([sys.argv[1],"--wire-v2"])
        dec=StreamDecoder();frames=list(dec.feed(raw));dec.finish()
        self.assertEqual(dec.bad,0);self.assertEqual([f.sequence for f in frames],[0,1])
        audit=TelemetryAudit()
        rows=[r for f in frames for r in audit.consume(f)]
        self.assertEqual([r[12] for r in rows],[0,1,3])
        self.assertEqual(rows[0][10:],(123,4,0,0,4,7,2,3))
        self.assertEqual(rows[-1][16],4)
        self.assertEqual((audit.frame_gaps,audit.sample_gaps,audit.missing_samples,audit.reject_delta),(0,1,1,1))
        self.assertTrue(audit.loss)
        self.assertIsNone(TelemetryAudit().summary()["missing_samples"])

    def test_v2_wrap_and_session(self):
        def batch(session,frame_seq,sample,rejected):
            payload=struct.pack("<BII",0x81,session,4)
            payload+=struct.pack("<IIBB6f",4,0,2,7,0,0,0,0,0,0)
            payload+=struct.pack("<IIIIBB",sample,rejected,7,9,2,3)
            return Frame(STREAM,frame_seq,payload)
        a=TelemetryAudit()
        a.consume(batch(1,0xffffffff,0xffffffff,0xffffffff))
        a.consume(batch(1,0,0,0))
        self.assertEqual((a.frame_gaps,a.sample_gaps,a.reject_delta),(0,0,1))
        a.consume(batch(2,0,0,0))
        self.assertEqual(a.session_changes,1)
        with self.assertRaises(ValueError):a.consume(Frame(STREAM,1,b"\x81"))
        health=decode_health(struct.pack("<IIIBII",2,4,3,1,5,20))
        self.assertEqual(health,dict(session_id=2,decimation=4,telemetry_rejected=3,last_sample_seq=5,last_tick=20))

if __name__=="__main__":
    unittest.main(argv=[sys.argv[0]])
