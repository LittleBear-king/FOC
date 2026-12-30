"""Offline audit only: every file is a temporary synthetic fixture."""
from pathlib import Path
import struct
import tempfile
from pyfoc.wire import Frame, STREAM
from pyfoc.replay import convert

def main():
    payload = bytes([1]) + struct.pack("<IIBB6f", 1, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    with tempfile.TemporaryDirectory(prefix="foc-audit-") as name:
        p = Path(name)
        first = Frame(STREAM, 0, payload).encode()
        second = Frame(STREAM, 1, payload).encode()
        bad = p / "truncated.focbin"
        bad.write_bytes(first + second[:-2])
        print("truncated tail count,bad,gaps =", convert(bad, p / "truncated.csv"))
        trial = p / "same-path.focbin"
        trial.write_bytes(first)
        size = trial.stat().st_size
        result = convert(trial, trial)
        print("same-path original size =", size, "convert result =", result,
              "new size =", trial.stat().st_size)

if __name__ == "__main__":
    main()
