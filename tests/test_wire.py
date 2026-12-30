import pathlib
import subprocess
import sys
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

if __name__=="__main__":
    unittest.main(argv=[sys.argv[0]])
