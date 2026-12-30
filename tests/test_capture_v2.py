import csv
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from pyfoc.replay import convert_report

check=unittest.TestCase()
with tempfile.TemporaryDirectory() as root:
    p=Path(root);raw=p/"capture.bin";out=p/"capture.csv"
    exe=sys.argv[1]
    subprocess.run([exe,str(raw),"--v2"],check=True)
    check.assertNotEqual(subprocess.run([exe,str(raw),"--v2"]).returncode,0)
    r=convert_report(raw,out)
    check.assertEqual((r["records"],r["schema"],r["partial"],r["bad_frames"]),(3000,2,False,0))
    check.assertEqual((r["missing_samples"],r["producer_reject_delta"]),(0,0))
    with out.open() as f:
        rows=list(csv.DictReader(f))
    check.assertEqual((len(rows),rows[0]["session_id"]),(3000,"1"))
    check.assertEqual((rows[0]["sample_seq"],rows[-1]["sample_seq"]),("0","2999"))
    check.assertEqual((rows[0]["execution"],rows[0]["identity_flags"]),("0","3"))
    print("C SIL v2 -> Python atomic CSV: 3000 rows, no reported in-window gaps")
