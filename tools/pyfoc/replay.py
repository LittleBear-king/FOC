"""Decode the real C service's binary SIL or recorded UART file to CSV."""
import argparse
import csv
from pathlib import Path
from .wire import StreamDecoder, STREAM, records

HEADER = ["tick","faults","state","flags","id","iq","id_ref","iq_ref","theta_primary","theta_shadow"]
def convert(src, dst):
    decoder=StreamDecoder();count=0;previous=None;gaps=0
    with open(src,"rb") as f, open(dst,"w",newline="") as o:
        w=csv.writer(o);w.writerow(HEADER)
        while chunk:=f.read(4096):
            for frame in decoder.feed(chunk):
                if frame.kind!=STREAM:continue
                if previous is not None and ((frame.sequence-previous)&0xffffffff)!=1:gaps+=1
                previous=frame.sequence
                values=records(frame);w.writerows(values);count+=len(values)
    return count,decoder.bad,gaps

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("input",type=Path);p.add_argument("output",type=Path)
    a=p.parse_args();count,bad,gaps=convert(a.input,a.output);print(f"records={count} invalid_frames={bad} sequence_discontinuities={gaps}")
    if not count or bad or gaps:raise SystemExit(2)
if __name__=="__main__":main()
