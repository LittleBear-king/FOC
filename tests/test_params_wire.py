import json
import pathlib
import subprocess
import sys
import tempfile
import unittest
import zlib

APP=pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0,str(APP/"tools"))
from pyfoc.params import MotorRecord, encode, decode

EXE=sys.argv.pop(1)
BASE=MotorRecord(profile_id=0x12345678,revision=2,pole_pairs=7,
                 rs=.23,ld=.00015,lq=.00017,flux=.003,inertia=.00002,friction=.00001)

class Wire(unittest.TestCase):
    def test_c_python_bytes_match(self):
        wire=encode(BASE)
        c=bytes.fromhex(subprocess.check_output([EXE,"--wire"],text=True))
        self.assertEqual(wire,c)
        d=decode(c)
        self.assertEqual((d.profile_id,d.revision,d.pole_pairs),(BASE.profile_id,2,7))
        self.assertAlmostEqual(d.rs,BASE.rs)
        self.assertEqual(encode(d),c)

    def test_reject_corrupt_or_invalid(self):
        data=encode(BASE)
        for i in range(len(data)):
            bad=bytearray(data);bad[i]^=1
            with self.assertRaises(ValueError):
                decode(bad)
        bad=bytearray(data);bad[4]=2
        bad[-4:]=zlib.crc32(bad[:-4]).to_bytes(4,'little')
        with self.assertRaises(ValueError):
            decode(bad)
        for name,v in [('flux',float('nan')),('ld',1e-50),('rs',1e40),
                       ('revision',0),('profile_id',2**32),('pole_pairs',0)]:
            with self.subTest(name=name),self.assertRaises(ValueError):
                encode(MotorRecord(**{**BASE.__dict__,name:v}))

    def test_cli_offline(self):
        with tempfile.TemporaryDirectory() as td:
            p=pathlib.Path(td)
            src=p/'params.json';out=p/'params.bin'
            src.write_text(json.dumps(BASE.__dict__))
            cmd=[sys.executable,'-m','pyfoc.params']
            subprocess.check_call(cmd+['pack',str(src),str(out)],cwd=APP/'tools')
            self.assertEqual(out.read_bytes(),encode(BASE))
            reply=subprocess.check_output(cmd+['inspect',str(out)],cwd=APP/'tools',text=True)
            self.assertEqual(json.loads(reply)['revision'],2)
            r=subprocess.run(cmd+['pack',str(src),str(out)],cwd=APP/'tools',capture_output=True)
            self.assertNotEqual(r.returncode,0)
            self.assertEqual(out.read_bytes(),encode(BASE))

if __name__=='__main__':
    unittest.main()
