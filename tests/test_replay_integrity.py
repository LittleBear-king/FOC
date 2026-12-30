import pathlib
import os
import struct
import sys
import tempfile
import unittest
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/"tools"))
from pyfoc.wire import Frame, STREAM
from pyfoc.replay import convert

def frame(seq):
    return Frame(STREAM,seq,bytes([1])+struct.pack("<IIBB6f",seq,0,0,0,0,0,0,0,0,0)).encode()

class ReplayIntegrity(unittest.TestCase):
    def test_truncated_tail(self):
        with tempfile.TemporaryDirectory() as path:
            root=pathlib.Path(path);src=root/"input";out=root/"output"
            src.write_bytes(frame(0)+frame(1)[:-1])
            self.assertEqual(convert(src,out),(1,1,0))
            self.assertFalse(out.exists())
            self.assertTrue(out.with_name(out.name+".partial").exists())
    def test_no_overwrite(self):
        with tempfile.TemporaryDirectory() as path:
            root=pathlib.Path(path);src=root/"input";out=root/"output"
            data=frame(0);src.write_bytes(data)
            out.write_bytes(b"sentinel")
            for target in (src,out):
                with self.assertRaises(FileExistsError):convert(src,target)
            self.assertEqual(src.read_bytes(),data)
            self.assertEqual(out.read_bytes(),b"sentinel")
            link=root/"alias";os.link(src,link)
            with self.assertRaises(FileExistsError):convert(src,link)
            symlink=root/"link";symlink.symlink_to(src)
            with self.assertRaises(FileExistsError):convert(src,symlink)
            self.assertEqual(src.read_bytes(),data)
    def test_valid_and_bad_payload(self):
        with tempfile.TemporaryDirectory() as path:
            root=pathlib.Path(path);src=root/"input";out=root/"output"
            src.write_bytes(frame(0)+frame(1))
            self.assertEqual(convert(src,out),(2,0,0))
            self.assertTrue(out.exists())
            out2=root/"out2"
            src.write_bytes(frame(0)+Frame(STREAM,1,b"\x05").encode())
            self.assertEqual(convert(src,out2),(1,1,0))
            self.assertFalse(out2.exists())
            self.assertTrue(out2.with_name(out2.name+".partial").exists())

if __name__=="__main__":unittest.main()
