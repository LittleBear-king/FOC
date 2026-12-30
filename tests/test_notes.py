import pathlib
import sys
import tempfile
import unittest
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/"tools"))
from pyfoc.notes import convert
class TestNotes(unittest.TestCase):
    def convert_text(self,body):
        with tempfile.TemporaryDirectory() as d:
            path=pathlib.Path(d)/"notes.csv";path.write_text("frequency_hz,duration_ms,peak_current_a\n"+body)
            return convert(path,20000,.12,600,80,10000)
    def test_isolated_tone_and_rest(self):
        c=self.convert_text("440,100,0.1\n0,20,0\n")
        self.assertIn("{440.0f, 0.1f, 2000u}",c)
        self.assertIn("{0.0f, 0.0f, 400u}",c)
    def test_reject_limits(self):
        for body in ("700,100,.1\n","440,1,.1\n","440,100,.2\n","0,100,.1\n","nan,100,.1\n"):
            with self.subTest(body=body),self.assertRaises(ValueError):self.convert_text(body)
if __name__=="__main__":unittest.main()
